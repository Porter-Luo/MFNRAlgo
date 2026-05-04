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
*     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND
AGREES
*     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
*     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
*     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
*     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
*     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY
WARRANTY
*     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
*     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
*     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK
SHALL ALSO
*     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
*     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
*
*     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
*     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S
OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
SOFTWARE LICENSE
*     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
*
*     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
*     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
************************************************************************************************/
#define LOG_TAG "AI3a_mgr_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaa_hal_private.h>
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

// Properties
#include <mtkcam-interfaces/utils/debug/Properties.h>

// NVRAM
#include <nvbuf_util.h>

// #include <cutils/properties.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

// for check MDLA
#include <fcntl.h>
// #include <sys/stat.h>
#include <sys/types.h>
#define APUSYS_DBGFS_QUEUE_MDLA "/d/apusys_midware/device/mdla/queue"
#define APUSYS_DBGFS_QUEUE_VPU "/d/apusys_midware/device/vpu/queue"

#include <IThreadAI3A.h>
#include <ai3a_mgr/ai3a_mgr.h>
#include <ai3a_mgr/ai3a_mgr_if.h>
#include <p1ggm_if.h>


#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <tuning/awb_flow_custom.h>

#include <aiga_if.h>

// #include <private/aaa_hal_private.h>
#include <private/aaa_utils.h>
#include <array>

#include <algorithm>
#include <vector>

// db path
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

#define FILE_NAME_SIZE 64
#define AIAWB_FPS 15
#define AIAWB_FPS_CAP 5
#define MAX_AI3A_FD_COUNT 15  // refer to face.h
#define AI3AO_WIDTH 256
#define AI3AO_HEIGHT 256
#define CACHE_FPS 5
#define AI3AO_DEPTH 8

P1GGM_NVRAM_T g_def_p1ggm_nvram = {
  {
    {  // gamma param
      {
        0  , 10  , 20  , 32  , 44  , 54  , 64  , 74  , 84  , 92  ,
       100 , 110 , 120 , 128 , 136 , 146 , 156 , 164 , 172 , 180 ,
       188 , 194 , 200 , 208 , 216 , 224 , 232 , 238 , 244 , 252 ,
       260 , 266 , 272 , 280 , 288 , 294 , 300 , 306 , 312 , 316 ,
       320 , 326 , 332 , 336 , 340 , 346 , 352 , 356 , 360 , 366 ,
       372 , 376 , 380 , 386 , 392 , 396 , 400 , 406 , 412 , 416 ,
       420 , 424 , 428 , 434 , 440 , 444 , 448 , 452 , 456 , 460 ,
       464 , 468 , 472 , 474 , 476 , 480 , 484 , 488 , 492 , 496 ,
       500 , 502 , 504 , 508 , 512 , 516 , 520 , 522 , 524 , 528 ,
       532 , 534 , 536 , 538 , 540 , 544 , 548 , 550 , 552 , 554 ,
       556 , 558 , 560 , 564 , 568 , 570 , 572 , 574 , 576 , 578 ,
       580 , 584 , 588 , 590 , 592 , 594 , 596 , 598 , 600 , 604 ,
       608 , 610 , 612 , 614 , 616 , 618 , 620 , 622 , 624 , 628 ,
       632 , 636 , 640 , 644 , 648 , 652 , 656 , 660 , 664 , 668 ,
       672 , 676 , 680 , 684 , 688 , 690 , 692 , 696 , 700 , 704 ,
       708 , 710 , 712 , 716 , 720 , 722 , 724 , 728 , 732 , 736 ,
       740 , 744 , 748 , 750 , 752 , 756 , 760 , 762 , 764 , 766 ,
       768 , 772 , 776 , 778 , 780 , 784 , 788 , 790 , 792 , 794 ,
       796 , 798 , 800 , 804 , 808 , 810 , 812 , 816 , 820 , 822 ,
       824 , 826 , 828 , 836 , 840 , 844 , 848 , 856 , 860 , 864 ,
       868 , 872 , 876 , 880 , 888 , 892 , 896 , 900 , 904 , 908 ,
       912 , 916 , 920 , 924 , 928 , 932 , 936 , 936 , 940 , 944 ,
       948 , 952 , 956 , 956 , 960 , 960 , 964 , 968 , 972 , 972 ,
       976 , 976 , 980 , 984 , 984 , 988 , 988 , 992 , 992 , 992 ,
       996 , 996 , 1000, 1004, 1004, 1008, 1008, 1008, 1008, 1008,
       1012, 1012, 1016, 1016, 1016, 1020
      },
      {
        0  , 26  , 52  , 80  , 108 , 134 , 160 , 172 , 184 , 196 ,
       208 , 222 , 236 , 248 , 260 , 272 , 284 , 292 , 300 , 308 ,
       316 , 324 , 332 , 338 , 344 , 350 , 356 , 360 , 364 , 370 ,
       376 , 382 , 388 , 394 , 400 , 404 , 408 , 414 , 420 , 424 ,
       428 , 434 , 440 , 444 , 448 , 452 , 456 , 460 , 464 , 470 ,
       476 , 480 , 484 , 488 , 492 , 496 , 500 , 504 , 508 , 510 ,
       512 , 516 , 520 , 524 , 528 , 532 , 536 , 540 , 544 , 546 ,
       548 , 552 , 556 , 560 , 564 , 566 , 568 , 572 , 576 , 578 ,
       580 , 584 , 588 , 590 , 592 , 596 , 600 , 602 , 604 , 608 ,
       612 , 614 , 616 , 620 , 624 , 626 , 628 , 632 , 636 , 638 ,
       640 , 644 , 648 , 650 , 652 , 654 , 656 , 658 , 660 , 662 ,
       664 , 666 , 668 , 672 , 676 , 678 , 680 , 682 , 684 , 686 ,
       688 , 690 , 692 , 694 , 696 , 698 , 700 , 702 , 704 , 708 ,
       712 , 716 , 720 , 724 , 728 , 732 , 736 , 740 , 744 , 748 ,
       752 , 756 , 760 , 764 , 768 , 772 , 776 , 780 , 784 , 786 ,
       788 , 792 , 796 , 798 , 800 , 804 , 808 , 810 , 812 , 816 ,
       820 , 824 , 828 , 830 , 832 , 836 , 840 , 842 , 844 , 848 ,
       852 , 854 , 856 , 860 , 864 , 866 , 868 , 870 , 872 , 874 ,
       876 , 880 , 884 , 886 , 888 , 890 , 892 , 894 , 896 , 900 ,
       904 , 906 , 908 , 912 , 920 , 924 , 928 , 932 , 932 , 936 ,
       940 , 944 , 944 , 948 , 952 , 956 , 956 , 960 , 964 , 968 ,
       968 , 972 , 972 , 976 , 976 , 980 , 980 , 980 , 980 , 984 ,
       984 , 988 , 988 , 992 , 992 , 992 , 992 , 996 , 996 , 996 ,
       996 , 1000, 1000, 1000, 1000, 1000, 1000, 1004, 1004, 1004,
       1004, 1004, 1008, 1008, 1008, 1008, 1008, 1008, 1012, 1012,
       1012, 1012, 1016, 1016, 1016, 1020
      }
    }
  },
  {  // tuning param
    1,              // mode
    8,            // low_contrast_thr
    {  // tuning_lut
      {  // contrast_wt_tbl
        50,   80, 100, 100, 100, 100, 100, 100, 100, 100, 100
      },
      {  // lv_wt_tbl
        33,   33,  33,  33,  33,  33,  33,  33,  33,  66,
        100, 100, 100, 100, 100, 100, 100, 100, 100, 100
      }
    },
    {  // tuning_smooth
      1,
      0,
      5
    },
    {  // tuning_flare
      0
    }
  }
};

typedef enum {
  AI3A_LOG_LV0 = 1,
  AI3A_LOG_LV1 = 2,
  AI3A_LOG_LV2 = 4,
} AI3A_LOG_LEVEL;


#define AI3A_LOG(fmt, arg...)                                    \
  do {                                                           \
    CAM_ULOGD(NSCam::Utils::ULog::MOD_AISEG_BASIC, fmt, ##arg); \
  } while (0)

#define AI3A_LOG_LV(level, ...)                                     \
  do {                                                              \
     if (level & m_i4LogLevel)                                      \
       CAM_ULOGD(NSCam::Utils::ULog::MOD_AISEG_BASIC, __VA_ARGS__);\
  } while (0)

#define AI3A_LOG_IF(cond, ...)                                      \
  do {                                                              \
    if (cond) {                                               \
      CAM_ULOGD(NSCam::Utils::ULog::MOD_AISEG_BASIC, __VA_ARGS__); \
    }                                                               \
  } while (0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define MY_INST_AI3A_MGR NS3Av3::INST_T<Ai3aMgr>
static std::array<MY_INST_AI3A_MGR, SENSOR_IDX_MAX> gMultitonAi3aMgr;
static int32_t default_dump = 0xFF;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Ai3aMgr* Ai3aMgr::getInstance(MINT32 const i4SensorIdx) {
  if ((i4SensorIdx >= SENSOR_IDX_MAX) || (i4SensorIdx < 0)) {
    // CAM_ULOGE("[%s] Unsupport sensor Index: %d\n", __FUNCTION__,
    // i4SensorIdx);
    return NULL;
  }

  MY_INST_AI3A_MGR& rSingleton = gMultitonAi3aMgr[i4SensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<Ai3aMgr>(i4SensorIdx);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Ai3aMgr::Ai3aMgr(MINT32 const i4SensorIndex)
    : m_i4DgbLog(0),
      m_i4LogLevel(0),
      m_i4DbgCatEnable(0),
      m_i4DumpCrzoEnable(0),
      m_i4DumpdbgEnable(0),
      m_i4DumpMapEnable(0),
      m_i4DumpFaOutEnable(0),
      m_i4DumpAISAbinEnable(0),
      m_i4DumpGaOutEnable(0),
      m_i4NDDDumpAISAEnable(0),
      m_i4NDDDumpAIGAEnable(0),
      m_i4AAAtraceEnable(0),
      // m_bAIFSDisable(0),
      m_i4P1GGM_Enable(0),
      m_pThreadAI3A_Seg(NULL),
      m_pThreadAI3A_E2E(NULL),
      m_pThreadAI3A_FS(NULL),
      m_yuvBuf(NULL),
      m_pAimember(NULL),
      m_pParam(NULL),
      m_pAifsmember(NULL),
      mpSensorProvider(NULL),
      m_i4SensorRot(0),
      m_i4SensorFacing(-1),
      m_i4SA_bufSize(0),
      m_i4SA_bufIndex(0),
      m_i4SA_dumpSize(0),
      m_i4GA_bufSize(0),
      m_i4GA_bufIndex(0),
      m_i4FS_bufSize(0),
      m_i4FS_dumpSize(0),
      m_i4FS_LabelbufSize(0),
      m_i4FS_bufIndex(0),
      m_pP1ggmParam(NULL),
      m_IONsize(0),
      m_i4AWBNvramIdx(0),
      m_i4MaxFPS(30000),
      m_i4RealFPS(30000),
      m_u4ExposureTime(1),
      m_i4Ori(0),
      m_i4SA_model(0),
      m_i4GA_model(0),
      m_i4FS_model(0),
      m_eAETargetMode(AE_MODE_NORMAL),
      m_i4ai3ao_size_w(256),
      m_i4ai3ao_size_h(256),
      m_bAdbAIAWBenable(MTKCAM_AIAWB_SUPPORT),
      m_i4ReadFeatureDbRes(0),
      m_i4ManualOrientation(0),
      m_i4ManualOrientationEnable(0),
      m_i4ManualAIAWB(0),
      m_i4AovEnable(0),
      m_fd_enable(0),
      m_faces(NULL),
      m_fd_area_cnt(0),
      m_i4tg_size_w(0),
      m_i4tg_size_h(0),
      m_i4support_fd_num(0),
      m_i4support_fd_range(0),
      m_i4fd_precheck_num(0),
      m_i4queueLen(1),
      m_i4aisa_run(0),
      m_i4sensor_idx(0),
      m_FeatureDBINITFlag(0),
      m_i4MasterIdx(0),
      m_i4SensorDev(0),
      m_genderNum(0),
      m_poseNum(0),
      m_landmarkNum(0),
      m_segcache_param(NULL),
      m_segcache_ret(eSEGCACHE_RETURN_NONE) {
  memset(&m_rAIInfo, 0, sizeof(AIInfo_T));
  memset(&m_rAIInfo_Runtime, 0, sizeof(AIInfo_T));
  memset(&m_rP1GGM_AEInfo, 0, sizeof(p1ggm_ae_info_t));
  memset(&m_rAWBStatInfo, 0, sizeof(AWB_STAT_INFO_T));
  memset(&m_rP1GGMsetting, 0, sizeof(P1GGM_SETTING_T));
  memset(&m_rAIAWBInfo, 0, sizeof(AIAWB_INFO_T));
  memset(&m_ai3ao_crop, 0, sizeof(ai3ao_t));

  memset(m_AISA_OutBuf, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(m_AIFS_OutBuf, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(m_AIGA_OutBuf, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(fd_area, 0, AI3A_MAX_FD_METER_AREAS * sizeof(ai3a_fd_area_t));

  memset(&m_ai3a_static_info, 0, sizeof(ai3a_static_info));

  memset(&aisa_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aiga_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aifs_thrd, 0, sizeof(AITHREAD_CTRL_T));

  memset(&m_FeatureHandle, 0, sizeof(FeatureUtil_Handle));
  memset(&m_Featurebuff, 0, sizeof(feature_all_Param));
  memset(&m_FeatureHelper, 0, sizeof(FeatureUtil_Helper));
  memset(&m_FeatureFuncSet, 0, sizeof(FeatureUtil_FuncSet));

  memset(&m_me_result, 0, sizeof(ai3a_me_result_t));
  memset(&m_segcache_in, 0, sizeof(segcache_input_t));
  memset(&m_segcache_out, 0, sizeof(segcache_output_t));
  memset(&m_segcache_runtime_info, 0, sizeof(segcache_runtime_info_t));

  vpubuff_info = {};

  // mpSensorProvider = NULL;

  for (int32_t i = 0; i < AIFA_MAX_FD_SUPPORT; i++) {
    m_pre_AIFS_RBuf[i] = NULL;
    m_pre_AIFS_GBuf[i] = NULL;
    m_pre_AIFS_BBuf[i] = NULL;
    m_pre_AIFS_YBuf[i] = NULL;
  }

  for (int32_t idx = 0; idx < AIOUTPUT_BUF_NUM; idx++) {
    for (int32_t fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
        m_AIFS_RBuf[idx][fd_cnt] = NULL;
        m_AIFS_GBuf[idx][fd_cnt] = NULL;
        m_AIFS_BBuf[idx][fd_cnt] = NULL;
        m_AIFS_YBuf[idx][fd_cnt] = NULL;
    }
  }

  m_pre_AIFS_OutBuf = NULL;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Ai3aMgr::~Ai3aMgr() {
  // FeatureDB delete
  FeatureUtil_Delete_In pDelete = { 0, 0 };
  pDelete.m_helper = &m_FeatureHelper;
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_UNINIT,
  reinterpret_cast<void*>(&pDelete), sizeof(FeatureUtil_Delete_In),
  NULL, 0);
}

int32_t ai3a_log_print(int cond, const char* format, ...) {
  int err = 0;
  char buffer[2048];

  if (cond) {
    va_list args;
    va_start(args, format);
    int len = vsnprintf(buffer, sizeof(buffer), format, args);
    if (len >= 0 && len < sizeof(buffer)) {
      AI3A_LOG("%.*s", len, buffer);
    }
    va_end(args);
  }
  return 0;
}

int32_t Ai3aMgr::Init(const ai3a_init_info_t& ai3a_init_info) {
  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()][%d] i4SensorIdx :%d\n", __FUNCTION__,
           ai3a_init_info.sensor_idx, ai3a_init_info.sensor_idx);

  m_i4sensor_idx = ai3a_init_info.sensor_idx;
  m_i4SensorDev = ai3a_init_info.sensor_dev;

  getPropInt("vendor.debug.ai3a_log.enable", &m_i4DgbLog, 0);

  // dump crzo
  getPropInt("vendor.ai3a.dumpCrzo.enable", &m_i4DumpCrzoEnable, 0);
  // dump debug output (VPU output)
  getPropInt("vendor.ai3a.dumpdbg.enable", &m_i4DumpdbgEnable, 0);
  // dump map
  getPropInt("vendor.ai3a.dumpMap.enable", &m_i4DumpMapEnable,  0);
  // dump latest map
  getPropInt("vendor.ai3a.dumpAISAbin.enable", &m_i4DumpAISAbinEnable, 0);
  // dump ga output
  getPropInt("vendor.ai3a.dumpGA.enable", &m_i4DumpGaOutEnable, 0);
  // dump fa output
  getPropInt("vendor.ai3a.dumpFA.enable", &m_i4DumpFaOutEnable, 0);
  // NDD dump AISA
  getPropInt("vendor.ai3a.NDDdumpAISA.enable", &m_i4NDDDumpAISAEnable, 0);
  // NDD dump AIGA
  getPropInt("vendor.ai3a.NDDdumpAIGA.enable", &m_i4NDDDumpAIGAEnable, 0);
  getPropInt("vendor.ai3a.aaatrace.enable", &m_i4AAAtraceEnable, 0);
  // CAT Log
  getPropInt("vendor.autotesttool.enable", &m_i4DbgCatEnable, 0);
  // Log level
  getPropInt("vendor.debug.ai3a_mgr.log.level", &m_i4LogLevel, 0);
  switch (m_i4LogLevel) {
    case 0:
      m_i4LogLevel = AI3A_LOG_LV0 | AI3A_LOG_LV1;
      break;
    case 1:
      m_i4LogLevel = AI3A_LOG_LV1;
      break;
    case 2:
      m_i4LogLevel = AI3A_LOG_LV0 | AI3A_LOG_LV1 | AI3A_LOG_LV2;
      break;
    default:
      m_i4LogLevel =  AI3A_LOG_LV0 | AI3A_LOG_LV1 | AI3A_LOG_LV2;
      break;
  }

  aisa_thrd.cap_fps = aisa_thrd.pv_fps = aiga_thrd.cap_fps = aiga_thrd.pv_fps
  = aifs_thrd.cap_fps = aifs_thrd.pv_fps = AIAWB_FPS;

  aisa_thrd.skipframe_ref = 0;
  aiga_thrd.skipframe_ref = 0;
  aifs_thrd.skipframe_ref = 0;

  aisa_thrd.skipframe = 0;
  aiga_thrd.skipframe = 0;
  aifs_thrd.skipframe = 0;

  if (aisa_thrd.state == AI3A_STATE_READYTOINIT) {
    m_pThreadAI3A_Seg = NULL;
    m_i4SA_bufIndex = 0;
    aisa_thrd.state = m_rAIInfo.eSaState = AI3A_STATE_INIT;
  }

  if (aiga_thrd.state == AI3A_STATE_READYTOINIT) {
    m_pThreadAI3A_E2E = NULL;
    m_i4GA_bufIndex = 0;
    aiga_thrd.state = m_rAIInfo.eGaState = AI3A_STATE_INIT;
  }

  if (aifs_thrd.state == AI3A_STATE_READYTOINIT) {
    m_pThreadAI3A_FS = NULL;
    m_i4FS_bufIndex = 0;
    aifs_thrd.state = m_rAIInfo.eFsState = AI3A_STATE_INIT;
  }

  memset(&m_rAIInfo, 0, sizeof(AIInfo_T));
  memset(&m_rP1GGM_AEInfo, 0, sizeof(p1ggm_ae_info_t));
  memset(&m_rAWBStatInfo, 0, sizeof(AWB_STAT_INFO_T));
  memset(&m_rP1GGMsetting, 0, sizeof(P1GGM_SETTING_T));
  memset(&m_rAIAWBInfo, 0, sizeof(AIAWB_INFO_T));

  m_FeatureHandle = {0, 0};

  memset(&m_Featurebuff, 0, sizeof(feature_all_Param));
  if (m_FeatureDBINITFlag == MFALSE) {
    // FeatureDB init
    m_FeatureFuncSet.print = &ai3a_log_print;
    m_FeatureHelper.sensor_idx = m_i4sensor_idx;
    m_FeatureHelper.db_info.map_db_path =
      sqlitemod::getDBPathFromInstall(ai3a_init_info.db_path);
    m_FeatureHelper.db_info.parm_db_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_feature>(ai3a_init_info.db_path);
    m_FeatureHelper.dubug_func = m_FeatureFuncSet;
    FeatureUtil_Init_In pInit = { 0, 0, 0 };
    pInit.m_helper = &m_FeatureHelper;

    FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_INIT,
    reinterpret_cast<void*>(&pInit), sizeof(FeatureUtil_Init_In),
    NULL, 0);

    m_FeatureDBINITFlag = MTRUE;
  }
  memset(&m_pre_fs_output, 0, sizeof(m_pre_fs_output));
  m_pre_AIFS_OutBuf = NULL;
  for (int32_t fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
      m_pre_AIFS_RBuf[fd_cnt] = NULL;
      m_pre_AIFS_GBuf[fd_cnt] = NULL;
      m_pre_AIFS_BBuf[fd_cnt] = NULL;
      m_pre_AIFS_YBuf[fd_cnt] = NULL;
  }

  return MTRUE;
}

int32_t Ai3aMgr::Uninit(const ai3a_uninit_info_t& ai3a_uninit_info) {
  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()][%d] p_aimember = %p , p_param = %p \n",
    __FUNCTION__, m_i4sensor_idx, m_pAimember, m_pParam);

  clearPreOutput();

  return MTRUE;
}

int32_t Ai3aMgr::readAIFeatureDB(const ai3a_start_info_t& ai3a_start_info) {
  m_FeatureHandle = ai3a_start_info.db_handle;
  feature_db_ParamMap feature_DBKeyStatus = { 0 };
  feature_db_ParamMap feature_paramMap = { 0 };
  feature_db_all_ParamPtr feature_paramData = { 0 };


  feature_paramMap.db_CustomIDFeature = ai3a_start_info.db_custom_00;
  feature_paramMap.db_ProjectIDFeature = ai3a_start_info.db_project;
  feature_paramMap.db_SensorIDFeature = ai3a_start_info.db_sensor_id;
  feature_paramMap.db_ActionIDFeature = ai3a_start_info.db_action;
  feature_paramMap.db_SensorModeIDFeature = ai3a_start_info.db_sensor_mode;
  feature_paramMap.db_AppIDFeature = ai3a_start_info.db_app;
  feature_paramMap.db_FeatureParamID = 0;
  feature_paramMap.db_CameraModuleIDFeature = ai3a_start_info.db_camera_module;
  feature_paramMap.db_SensorFeatureIDFeature =
    ai3a_start_info.db_sensor_feature;
  feature_paramMap.db_CustomFeatureIDFeature =
    ai3a_start_info.db_custom_feature;
  feature_paramMap.db_AppSizeIDFeature = ai3a_start_info.db_app_size;

  AI3A_LOG_IF(m_i4DgbLog, "[%s] paramMap:(%zu)(%d,%d,%d,%d,%d,%d,"
    "%d,%d,%d,%d)\n",
    __FUNCTION__,
    sizeof(feature_paramMap),
    feature_paramMap.db_CustomIDFeature,
    feature_paramMap.db_ProjectIDFeature,
    feature_paramMap.db_SensorIDFeature,
    feature_paramMap.db_ActionIDFeature,
    feature_paramMap.db_SensorModeIDFeature,
    feature_paramMap.db_AppIDFeature,
    feature_paramMap.db_CameraModuleIDFeature,
    feature_paramMap.db_SensorFeatureIDFeature,
    feature_paramMap.db_CustomFeatureIDFeature,
    feature_paramMap.db_AppSizeIDFeature);

  // FeatureDB ReadData
  FeatureUtil_LoadData_In pLoadData_in = { 0, 0, 0 };
  pLoadData_in.m_paramap = &feature_paramMap;
  pLoadData_in.m_helper = &m_FeatureHelper;
  feature_all_Param* pLoadData_out = &m_Featurebuff;
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_LOAD_DATA,
  reinterpret_cast<void*>(&pLoadData_in),
  sizeof(feature_db_ParamMap),
  reinterpret_cast<void*>(pLoadData_out),
  sizeof(feature_all_Param));

  // FeatureDB GetKeyStatus
  FeatureUtil_GetKeyStatus_In pGetKeyStatus_in = { 0, 0 };
  pGetKeyStatus_in.m_helper = &m_FeatureHelper;
  feature_db_ParamMap* pGetKeyStatus_out = &feature_DBKeyStatus;
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_GET_DB_KEY,
  reinterpret_cast<void*>(&pGetKeyStatus_in),
  sizeof(FeatureUtil_GetKeyStatus_In),
  reinterpret_cast<void*>(pGetKeyStatus_out),
  sizeof(feature_db_ParamMap));

  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] DBKeyStatus:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
                              __FUNCTION__,
                              feature_DBKeyStatus.db_CustomIDFeature,
                              feature_DBKeyStatus.db_ProjectIDFeature,
                              feature_DBKeyStatus.db_SensorIDFeature,
                              feature_DBKeyStatus.db_ActionIDFeature,
                              feature_DBKeyStatus.db_SensorModeIDFeature,
                              feature_DBKeyStatus.db_AppIDFeature,
                              feature_DBKeyStatus.db_CameraModuleIDFeature,
                              feature_DBKeyStatus.db_SensorFeatureIDFeature,
                              feature_DBKeyStatus.db_CustomFeatureIDFeature,
                              feature_DBKeyStatus.db_AppSizeIDFeature,
                              feature_DBKeyStatus.db_FeatureParamID);

  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] mode/lowthr/contrasttbl:(%d,%d,%d)\n",
                              __FUNCTION__,
                              m_Featurebuff.misc_group.mode,
                              m_Featurebuff.misc_group.lowcontrastthr,
                              m_Featurebuff.misc_group.contrastwttbl[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] lvtbltbl/smoothen/waitaestable:(%d,%d,%d)\n",
                              __FUNCTION__,
                              m_Featurebuff.misc_group.lvwttbl[5],
                              m_Featurebuff.misc_group.smoothenable,
                              m_Featurebuff.misc_group.waitaestable);
  AI3A_LOG_IF(m_i4DgbLog, "[%s] [feature_db] speed/flareen:(%d,%d)\n",
                              __FUNCTION__,
                              m_Featurebuff.misc_group.speed,
                              m_Featurebuff.misc_group.flareenable);
  AI3A_LOG_IF(m_i4DgbLog,
    "[%s] [feature_db] aisegenable:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
                      __FUNCTION__, m_Featurebuff.aisegenable_group.enable,
                      m_Featurebuff.aisegenable_group.isothr,
                      m_Featurebuff.aisegenable_group.lvthr,
                      m_Featurebuff.aisegenable_group.countthr,
                      m_Featurebuff.aisegenable_group.modelname,
                      m_Featurebuff.aisegenable_group.capfps,
                      m_Featurebuff.aisegenable_group.pvfps,
                      m_Featurebuff.aisegenable_group.boostvalue,
                      m_Featurebuff.aisegenable_group.deadline,
                      m_Featurebuff.aisegenable_group.rotate_en,
                      m_Featurebuff.aisegenable_group.cap_modelname,
                      m_Featurebuff.aisegenable_group.smooth_num);
  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] aiawbenable_group:(%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
                      __FUNCTION__, m_Featurebuff.aiawbenable_group.enable,
                      m_Featurebuff.aiawbenable_group.isothr,
                      m_Featurebuff.aiawbenable_group.lvthr,
                      m_Featurebuff.aiawbenable_group.countthr,
                      m_Featurebuff.aiawbenable_group.modelname,
                      m_Featurebuff.aiawbenable_group.capfps,
                      m_Featurebuff.aiawbenable_group.pvfps,
                      m_Featurebuff.aiawbenable_group.boostvalue,
                      m_Featurebuff.aiawbenable_group.deadline);
  AI3A_LOG_IF(m_i4DgbLog,
  "[%s] [feature_db] aiawbenable_sensorcal:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
                      __FUNCTION__,
                      m_Featurebuff.aiawbenable_group.sensorcal[0],
                      m_Featurebuff.aiawbenable_group.sensorcal[1],
                      m_Featurebuff.aiawbenable_group.sensorcal[2],
                      m_Featurebuff.aiawbenable_group.sensorcal[3],
                      m_Featurebuff.aiawbenable_group.sensorcal[4],
                      m_Featurebuff.aiawbenable_group.sensorcal[5],
                      m_Featurebuff.aiawbenable_group.sensorcal[6],
                      m_Featurebuff.aiawbenable_group.sensorcal[7],
                      m_Featurebuff.aiawbenable_group.sensorcal[8],
                      m_Featurebuff.aiawbenable_group.sensorcal[9]);
  AI3A_LOG_IF(m_i4DgbLog,
    "[%s] [feature_db] aifsenable:(%d,%d,%d,%d,%d,%d,%d,%d,"
                          "%d,%d,%d,%d,%d,%d)\n",
                      __FUNCTION__, m_Featurebuff.aifsenable_group.enable,
                      m_Featurebuff.aifsenable_group.isothr,
                      m_Featurebuff.aifsenable_group.lvthr,
                      m_Featurebuff.aifsenable_group.countthr,
                      m_Featurebuff.aifsenable_group.modelname,
                      m_Featurebuff.aifsenable_group.capfps,
                      m_Featurebuff.aifsenable_group.pvfps,
                      m_Featurebuff.aifsenable_group.boostvalue,
                      m_Featurebuff.aifsenable_group.deadline,
                      m_Featurebuff.aifsenable_group.supportFsNum,
                      m_Featurebuff.aifsenable_group.supportFdRange,
                      m_Featurebuff.aifsenable_group.rotate_en,
                      m_Featurebuff.aifsenable_group.thread_en,
                      m_Featurebuff.aifsenable_group.fd_precheck_num);
  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] aifsenable_fdwinMinSize:(%d,%d,%d)\n",
                      __FUNCTION__,
                      m_Featurebuff.aifsenable_group.fdwinMinSize[0],
                      m_Featurebuff.aifsenable_group.fdwinMinSize[1],
                      m_Featurebuff.aifsenable_group.fdwinMinSize[2]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] aifsenable_fdwinLeftPadding:(%d,%d,%d,%d,%d,%d)\n",
                      __FUNCTION__,
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] aifsenable_fdwinRightPadding:(%d,%d,%d,%d,%d,%d)\n",
                      __FUNCTION__,
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] aifsenable_fdwinTopPadding:(%d,%d,%d,%d,%d,%d)\n",
                      __FUNCTION__,
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[%s] [feature_db] aifsenable_fdwinBottomPadding:(%d,%d,%d,%d,%d,%d))\n",
                      __FUNCTION__,
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[5]);
  return MTRUE;
}

int32_t Ai3aMgr::Start(const ai3a_start_info_t& ai3a_start_info) {
  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()][%d] AISA_state = %d,"
    " m_eAIGA_state = %d \n", __FUNCTION__,
    m_i4sensor_idx, aisa_thrd.state, aiga_thrd.state);

  memset(&m_rAIInfo, 0, sizeof(AIInfo_T));
  memset(&m_rP1GGM_AEInfo, 0, sizeof(p1ggm_ae_info_t));
  memset(&m_rAWBStatInfo, 0, sizeof(AWB_STAT_INFO_T));
  memset(&m_rP1GGMsetting, 0, sizeof(P1GGM_SETTING_T));
  memset(&m_rAIAWBInfo, 0, sizeof(AIAWB_INFO_T));
  memset(&aisa_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aiga_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aifs_thrd, 0, sizeof(AITHREAD_CTRL_T));

  sem_init(&(aisa_thrd.sem_stop), 0, 0);
  sem_init(&(aiga_thrd.sem_stop), 0, 0);
  sem_init(&(aifs_thrd.sem_stop), 0, 0);

  aisa_thrd.runtime_enable = 1;
  aisa_thrd.runtime_count = 0;
  aisa_thrd.runtime_skip = 0;
  aiga_thrd.runtime_enable = 1;
  aiga_thrd.runtime_count = 0;
  aiga_thrd.runtime_skip = 0;
  aifs_thrd.runtime_enable = 1;
  aifs_thrd.runtime_count = 0;
  aifs_thrd.runtime_skip = 0;

  aisa_thrd.skipframe = 0;
  aiga_thrd.skipframe = 0;
  aifs_thrd.skipframe = 0;
  aisa_thrd.queue_len = -1;
  aiga_thrd.queue_len = -1;
  aifs_thrd.queue_len = -1;
  m_i4ManualOrientation = 0;
  m_i4ManualOrientationEnable = 0;
  m_i4ManualAIAWB = 0;
  m_i4queueLen = 1;  // preview

  if (aisa_thrd.state == AI3A_STATE_READYTOINIT) {
    m_pThreadAI3A_Seg = NULL;
    m_i4SA_bufIndex = 0;
    m_pParam = NULL;
    aisa_thrd.state = m_rAIInfo.eSaState = AI3A_STATE_INIT;
  }

  if (aiga_thrd.state == AI3A_STATE_READYTOINIT) {
    m_pThreadAI3A_E2E = NULL;
    m_i4GA_bufIndex = 0;
    m_pAimember = NULL;
    aiga_thrd.state = m_rAIInfo.eGaState = AI3A_STATE_INIT;
  }

  if (aifs_thrd.state == AI3A_STATE_READYTOINIT) {
    m_pThreadAI3A_FS = NULL;
    m_i4FS_bufIndex = 0;
    m_pAifsmember = NULL;
    aifs_thrd.state = m_rAIInfo.eFsState = AI3A_STATE_INIT;
    ai3ao_release_id.clear();
  }

  if (mpSensorProvider == NULL) {
    mpSensorProvider = NSCam::Utils::SensorProvider::createInstance(LOG_TAG);

    if (mpSensorProvider != NULL) {
      MUINT32 interval = 60;

      if (mpSensorProvider->enableSensor(NSCam::Utils::SENSOR_TYPE_ACCELERATION,
                                         interval)) {
        AI3A_LOG("enable SensorProvider success");
      } else {
        CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
                  "Enable SensorProvider fail");
      }
    }
  }

  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()][%d][DB_key] sensor_id(0x%x) action(%d)"
   " project(%d) sensor_mode(%d) custom_00(%d) app(%d)"
   " cameramodule(%d) sensorfeature(%d) customfeature(%d)\n", __FUNCTION__,
   m_i4sensor_idx,
   ai3a_start_info.db_sensor_id, ai3a_start_info.db_action,
   ai3a_start_info.db_project, ai3a_start_info.db_sensor_mode,
   ai3a_start_info.db_custom_00, ai3a_start_info.db_app,
   ai3a_start_info.db_camera_module, ai3a_start_info.db_sensor_feature,
   ai3a_start_info.db_custom_feature);

  // P1GGM init
  P1GGM_NVRAM_T p1ggm_input = {};
  int err;

  if (m_i4ReadFeatureDbRes == MFALSE) {
    m_i4ReadFeatureDbRes = readAIFeatureDB(ai3a_start_info);

    AI3A_LOG_IF(m_i4DgbLog, "[%s] read AI feature DB result:%d\n",
      __FUNCTION__, m_i4ReadFeatureDbRes);

    if (m_i4ReadFeatureDbRes == MTRUE) {
      feature_db_all_ParamPtr *pParam =
          (struct feature_db_all_ParamPtr *)m_FeatureHandle.pDataPtr;

      // P1GGM
      for (int entry = 0; entry < P1GGM_TBL_SIZE; entry++) {
        p1ggm_input.curve_param.enc_nvram_p1ggm[0][entry] =
          m_Featurebuff.gamma_group.gamma0[entry];
        p1ggm_input.curve_param.enc_nvram_p1ggm[1][entry] =
          m_Featurebuff.gamma_group.gamma1[entry];
      }
      p1ggm_input.tuning_param.mode = m_Featurebuff.misc_group.mode;
      p1ggm_input.tuning_param.low_contrast_thr =
          m_Featurebuff.misc_group.lowcontrastthr;
      for (int entry = 0; entry < P1GGM_CONTRAST_WEIGHTING_TBL_NUM; entry++) {
        p1ggm_input.tuning_param.tuning_lut.contrast_wt_tbl[entry] =
          m_Featurebuff.misc_group.contrastwttbl[entry];
      }
      for (int entry = 0; entry < P1GGM_LV_WEIGHTING_TBL_NUM; entry++) {
        p1ggm_input.tuning_param.tuning_lut.lv_wt_tbl[entry]=
          m_Featurebuff.misc_group.lvwttbl[entry];
      }
      p1ggm_input.tuning_param.tuning_smooth.enable =
          m_Featurebuff.misc_group.smoothenable;
      p1ggm_input.tuning_param.tuning_smooth.wait_ae_stable =
          m_Featurebuff.misc_group.waitaestable;
      p1ggm_input.tuning_param.tuning_smooth.speed =
          m_Featurebuff.misc_group.speed;
      p1ggm_input.tuning_param.tuning_flare.enable =
          m_Featurebuff.misc_group.flareenable;

      // SA
      aisa_thrd.enable = m_Featurebuff.aisegenable_group.enable;
      aisa_thrd.runtime_iso_thr = m_Featurebuff.aisegenable_group.isothr;
      aisa_thrd.runtime_cnt_thr = m_Featurebuff.aisegenable_group.countthr;
      aisa_thrd.pv_fps = m_Featurebuff.aisegenable_group.pvfps;
      aisa_thrd.cap_fps = m_Featurebuff.aisegenable_group.capfps;
      aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aisa_thrd.pv_fps);
      m_i4SA_model = m_Featurebuff.aisegenable_group.modelname;

      // GA
      aiga_thrd.enable = m_Featurebuff.aiawbenable_group.enable;
      aiga_thrd.runtime_iso_thr = m_Featurebuff.aiawbenable_group.isothr;
      aiga_thrd.runtime_cnt_thr = m_Featurebuff.aiawbenable_group.countthr;
      aiga_thrd.pv_fps = m_Featurebuff.aiawbenable_group.pvfps;
      aiga_thrd.cap_fps = m_Featurebuff.aiawbenable_group.capfps;
      aiga_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aiga_thrd.pv_fps);
      m_i4GA_model = m_Featurebuff.aiawbenable_group.modelname;

      // FS
      aifs_thrd.enable = m_Featurebuff.aifsenable_group.enable;
      aifs_thrd.runtime_iso_thr = m_Featurebuff.aifsenable_group.isothr;
      aifs_thrd.runtime_cnt_thr = m_Featurebuff.aifsenable_group.countthr;
      aifs_thrd.pv_fps = m_Featurebuff.aifsenable_group.pvfps;
      aifs_thrd.cap_fps = m_Featurebuff.aifsenable_group.capfps;
      aifs_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aifs_thrd.pv_fps);
      m_i4FS_model = m_Featurebuff.aifsenable_group.modelname;
      m_i4support_fd_range = m_Featurebuff.aifsenable_group.supportFdRange;
      m_i4support_fd_num = m_Featurebuff.aifsenable_group.supportFsNum;
      m_i4fd_precheck_num = m_Featurebuff.aifsenable_group.fd_precheck_num;
      for (int32_t i = 0; i < 3; i++) {
        m_i4fdwinMinSize[i] = m_Featurebuff.aifsenable_group.fdwinMinSize[i];
      }
      for (int32_t idx = 0; idx < 6; idx++) {
        m_i4fdwinLeftPadding[idx] =
          m_Featurebuff.aifsenable_group.fdwinLeftPadding[idx];
        m_i4fdwinRightPadding[idx] =
          m_Featurebuff.aifsenable_group.fdwinRightPadding[idx];
        m_i4fdwinTopPadding[idx] =
          m_Featurebuff.aifsenable_group.fdwinTopPadding[idx];
        m_i4fdwinBottomPadding[idx] =
          m_Featurebuff.aifsenable_group.fdwinBottomPadding[idx];
      }

      // Sensor config
      for (int32_t idx = 0; idx < 28; idx++) {
        m_sensorcal[idx] = m_Featurebuff.aiawbenable_group.sensorcal[idx];
      }
    } else {
      AI3A_LOG_LV(AI3A_LOG_LV0, "[%s] read AI feature DB failed!\n",
        __FUNCTION__);
      aisa_thrd.enable = 0;
      aisa_thrd.runtime_iso_thr = 0;
      aisa_thrd.runtime_cnt_thr = 0;
      aiga_thrd.enable = 0;
      aiga_thrd.runtime_iso_thr = 0;
      aiga_thrd.runtime_cnt_thr = 0;
      aifs_thrd.enable = 0;
      aifs_thrd.runtime_iso_thr = 0;
      aifs_thrd.runtime_cnt_thr = 0;
      p1ggm_input = g_def_p1ggm_nvram;
    }
  }
  // check AOV enable setting
  if (m_i4AovEnable == 1) {
    AI3A_LOG("[%s()][%d] AOV is enabled: seg_en(%d->0) e2e_en(%d->0) "
      "fs_en(%d->0))", __FUNCTION__, m_i4sensor_idx,
      aisa_thrd.enable, aiga_thrd.enable, aifs_thrd.enable);
    aisa_thrd.enable = 0;
    aiga_thrd.enable = 0;
    aifs_thrd.enable = 0;
  }

  if (m_pP1ggmParam == NULL) {
    if (m_i4AAAtraceEnable)
      AAA_TRACE_D("p1ggm_init");
    m_pP1ggmParam = p1ggm_init(p1ggm_input);
    if (m_i4AAAtraceEnable)
      AAA_TRACE_END_D;
  }

  AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][%d][done]AISA_state(%d) AIGA_state(%d) AIFS_state(%d)"
      " m_pP1ggmParam (%p)"
      " [SEG] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d)"
      " [E2E] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d)"
      " [FS] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d)"
      " fd_num(%d) fd_range(%d)",
      __FUNCTION__, m_i4sensor_idx,
      aisa_thrd.state, aiga_thrd.state, aifs_thrd.state,
      m_pP1ggmParam,
      aisa_thrd.enable, aisa_thrd.runtime_iso_thr, aisa_thrd.runtime_cnt_thr,
      aisa_thrd.pv_fps, aisa_thrd.cap_fps,
      aiga_thrd.enable, aiga_thrd.runtime_iso_thr, aiga_thrd.runtime_cnt_thr,
      aiga_thrd.pv_fps, aiga_thrd.cap_fps,
      aifs_thrd.enable, aifs_thrd.runtime_iso_thr, aifs_thrd.runtime_cnt_thr,
      aifs_thrd.pv_fps, aifs_thrd.cap_fps,
      m_i4support_fd_num, m_i4support_fd_range);

  AI3A_LOG_IF(m_i4DgbLog,
      "[%s()][%d] sizeof(P1GGM_NVRAM_T):%zu/%d/%d/%zu, %d/%d/%d/%d/%d/%d/%d/%d",
      __FUNCTION__, m_i4sensor_idx,
      sizeof(p1ggm_curve_param_t), P1GGM_TBL_NUM, P1GGM_TBL_SIZE,
      sizeof(int), p1ggm_input.curve_param.enc_nvram_p1ggm[0][0],
      p1ggm_input.curve_param.enc_nvram_p1ggm[0][1],
      p1ggm_input.curve_param.enc_nvram_p1ggm[0][2],
      p1ggm_input.curve_param.enc_nvram_p1ggm[0][3],
      p1ggm_input.curve_param.enc_nvram_p1ggm[1][252],
      p1ggm_input.curve_param.enc_nvram_p1ggm[1][253],
      p1ggm_input.curve_param.enc_nvram_p1ggm[1][254],
      p1ggm_input.curve_param.enc_nvram_p1ggm[1][255]);

  getPropInt("vendor.debug.aisa.disable", &aisa_thrd.adb_disable, 0);
  getPropInt("vendor.debug.aiga.disable", &aiga_thrd.adb_disable, 0);
  getPropInt("vendor.debug.aifs.disable", &aifs_thrd.adb_disable, 0);

  // get aifs previous output for default setting
  if ((aifs_thrd.enable == 1) && (aifs_thrd.adb_disable == 0)) {
    getPreOutput();
  }

  return MTRUE;
}

int32_t Ai3aMgr::Stop(const ai3a_stop_info_t& ai3a_stop_info) {
  AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][%d] AISA_state(%d) m_eAIGA_state(%d), p_aimember = %p, p_param "
      "= %p, m_pP1ggmParam = %p \n",
      __FUNCTION__, m_i4sensor_idx,
      aisa_thrd.state, aiga_thrd.state, m_pAimember, m_pParam,
      m_pP1ggmParam);

  if (mpSensorProvider != NULL) {
    mpSensorProvider->disableSensor(NSCam::Utils::SENSOR_TYPE_ACCELERATION);
    mpSensorProvider = NULL;
  }

  if (m_pP1ggmParam != NULL) {
    p1ggm_deinit(m_pP1ggmParam);
    m_pP1ggmParam = NULL;
  }

  // keep aifs output
  clearPreOutput();
  savePreOutput();

  // SA stop
  {
    std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);

    if (aisa_thrd.state == AI3A_STATE_INIT) {
      if (aisa_thrd.enable && (!aisa_thrd.adb_disable)) {
        m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_UNINIT;
        m_rAIInfo.p_param = m_pParam;

        if ((m_pParam != NULL) && (m_pThreadAI3A_Seg != NULL))  {
          ThreadAI3A::getInstance(m_pThreadAI3A_Seg)
            ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo, m_rAWBStatInfo);
        } else {
          m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_READYTOINIT;
        }
      } else {
        m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_READYTOINIT;
      }
    } else if (aisa_thrd.state == AI3A_STATE_READY) {
      m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_UNINIT;
      m_rAIInfo.p_param = m_pParam;

      if ((m_pParam != NULL) && (m_pThreadAI3A_Seg != NULL)) {
        ThreadAI3A::getInstance(m_pThreadAI3A_Seg)
          ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo, m_rAWBStatInfo);
      } else {
        m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_READYTOINIT;
      }
    } else if ((aisa_thrd.state == AI3A_STATE_RUN) ||
               (aisa_thrd.state == AI3A_STATE_PROCESS)) {
      m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_WAIT_UNINIT;
    } else if (aisa_thrd.state == AI3A_STATE_INIT_FAIL) {
      m_rAIInfo.p_param = m_pParam = NULL;
      aisa_thrd.state = m_rAIInfo.eSaState = AI3A_STATE_READYTOINIT;
    }
  }

  // GA stop
  {
    std::lock_guard<std::mutex> autoLock(aiga_thrd.state_mtx);

    if (aiga_thrd.state == AI3A_STATE_INIT) {
      if (aiga_thrd.enable && (!aiga_thrd.adb_disable)) {
        m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_UNINIT;
        m_rAIInfo.p_aimember = m_pAimember;

        if ((m_pAimember != NULL) && (m_pThreadAI3A_E2E != NULL)) {
          ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
            ->postCmd(NULL, AI3A_THREAD_E2E, m_rAIInfo, m_rAWBStatInfo);
        } else {
          m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_READYTOINIT;
        }
      } else {
        m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_READYTOINIT;
      }
    } else if (aiga_thrd.state == AI3A_STATE_READY) {
      m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_UNINIT;
      m_rAIInfo.p_aimember = m_pAimember;

      if ((m_pAimember != NULL) && (m_pThreadAI3A_E2E != NULL)) {
        ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
          ->postCmd(NULL, AI3A_THREAD_E2E, m_rAIInfo, m_rAWBStatInfo);
      } else {
        m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_READYTOINIT;
      }
    } else if ((aiga_thrd.state == AI3A_STATE_RUN) ||
               (aiga_thrd.state == AI3A_STATE_PROCESS)) {
      m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_WAIT_UNINIT;
    }  else if (aiga_thrd.state == AI3A_STATE_INIT_FAIL) {
      m_rAIInfo.p_aimember = m_pAimember = NULL;
      aiga_thrd.state = m_rAIInfo.eGaState = AI3A_STATE_READYTOINIT;
    }
  }

  // FS stop
  {
    std::lock_guard<std::mutex> autoLock(aifs_thrd.state_mtx);

    if (aifs_thrd.state == AI3A_STATE_INIT) {
      if (aifs_thrd.enable && (!aifs_thrd.adb_disable)) {
        m_rAIInfo.eFsState = aifs_thrd.state = AI3A_STATE_UNINIT;
        m_rAIInfo.p_aifs_member = m_pAifsmember;

        if ((m_pAifsmember != NULL) && (m_pThreadAI3A_FS != NULL))  {
          ThreadAI3A::getInstance(m_pThreadAI3A_FS)
            ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo, m_rAWBStatInfo);
        } else {
          m_rAIInfo.eFsState = aifs_thrd.state = AI3A_STATE_READYTOINIT;
        }
      } else {
        m_rAIInfo.eFsState = aifs_thrd.state = AI3A_STATE_READYTOINIT;
      }
    } else if (aifs_thrd.state == AI3A_STATE_READY) {
      m_rAIInfo.eFsState = aifs_thrd.state = AI3A_STATE_UNINIT;
      m_rAIInfo.p_aifs_member = m_pAifsmember;

      if ((m_pAifsmember != NULL) && (m_pThreadAI3A_FS != NULL)) {
        ThreadAI3A::getInstance(m_pThreadAI3A_FS)
          ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo, m_rAWBStatInfo);
      } else {
        m_rAIInfo.eFsState = aifs_thrd.state = AI3A_STATE_READYTOINIT;
      }
    } else if ((aifs_thrd.state == AI3A_STATE_RUN) ||
               (aifs_thrd.state == AI3A_STATE_PROCESS)) {
      m_rAIInfo.eFsState = aifs_thrd.state = AI3A_STATE_WAIT_UNINIT;
    } else if (aifs_thrd.state == AI3A_STATE_INIT_FAIL) {
      m_rAIInfo.p_aifs_member = m_pAifsmember = NULL;
      aifs_thrd.state = m_rAIInfo.eFsState = AI3A_STATE_READYTOINIT;
    }
  }

  AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][%d] before wait: AISA_state(%d) AIGA_state(%d) AIFS_state(%d) "
      "p_aimember(%p) p_param(%p) Aifsmember(%p) m_pP1ggmParam(%p)\n",
      __FUNCTION__, m_i4sensor_idx,
      aisa_thrd.state, aiga_thrd.state, aifs_thrd.state,
      m_pAimember, m_pParam, m_pAifsmember, m_pP1ggmParam);

  // feature DB
  if (m_i4ReadFeatureDbRes == MTRUE) {
    m_i4ReadFeatureDbRes = MFALSE;
  }

  // SA wait
  if (m_pThreadAI3A_Seg != NULL) {
    if ((m_pParam != NULL) || (aisa_thrd.state == AI3A_STATE_WAIT_UNINIT)) {
      AI3A_LOG("[%s()][AISA]wait --\n", __FUNCTION__);
      // "[%s()][AISA]wait --: sem_stop(%d)\n", __FUNCTION__,
      // aisa_thrd.sem_stop);
      sem_wait(&aisa_thrd.sem_stop);
    }
  } else {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] m_pThreadAI3A_Seg is NULL !\n", __FUNCTION__);
  }

  // GA wait
  if (m_pThreadAI3A_E2E != NULL) {
    if ((m_pAimember != NULL) || (aiga_thrd.state == AI3A_STATE_WAIT_UNINIT)) {
      AI3A_LOG("[%s()][AIGA]wait --\n", __FUNCTION__);
      // "[%s()][AIGA]wait --: sem_stop(%d)\n", __FUNCTION__,
      // aiga_thrd.sem_stop);
      sem_wait(&aiga_thrd.sem_stop);
    }
  } else {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] m_pThreadAI3A_E2E is NULL !\n", __FUNCTION__);
  }

  // FS wait
  if (m_pThreadAI3A_FS != NULL) {
    if ((m_pAifsmember != NULL) ||
       (aifs_thrd.state == AI3A_STATE_WAIT_UNINIT)) {
      AI3A_LOG("[%s()][AIFS]wait --\n", __FUNCTION__);
      // "[%s()][AIFS]wait --: sem_stop(%d)\n", __FUNCTION__,
      // aifs_thrd.sem_stop);
      sem_wait(&aifs_thrd.sem_stop);
    }
  } else {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] m_pThreadAI3A_Fs is NULL !\n", __FUNCTION__);
  }

  // SA/GA/FS destroy Instance
  if (m_pThreadAI3A_Seg != NULL) {
    m_pThreadAI3A_Seg->destroyInstance();
    m_pThreadAI3A_Seg = NULL;
  }

  if (m_pThreadAI3A_E2E != NULL) {
    m_pThreadAI3A_E2E->destroyInstance();
    m_pThreadAI3A_E2E = NULL;
  }

  if (m_pThreadAI3A_FS != NULL) {
    m_pThreadAI3A_FS->destroyInstance();
    m_pThreadAI3A_FS = NULL;
  }

  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s()][%d][done] - AISA_state(%d) AIGA_state(%d) AIFS_state(%d) \n",
    __FUNCTION__, m_i4sensor_idx,
    aisa_thrd.state, aiga_thrd.state, aifs_thrd.state);

  // clear stt sp
  m_rAIInfo_Runtime.ga_sp = NULL;
  m_rAIInfo_Runtime.fa_sp = NULL;
  m_rAIInfo.ga_sp = NULL;
  m_rAIInfo.fa_sp = NULL;

  // reset output buffer
  memset(&m_rAIInfo, 0, sizeof(AIInfo_T));
  memset(&m_rAIInfo_Runtime, 0, sizeof(AIInfo_T));
  memset(&m_rP1GGM_AEInfo, 0, sizeof(p1ggm_ae_info_t));
  memset(&m_rAWBStatInfo, 0, sizeof(AWB_STAT_INFO_T));
  memset(&m_rP1GGMsetting, 0, sizeof(P1GGM_SETTING_T));
  memset(&m_rAIAWBInfo, 0, sizeof(AIAWB_INFO_T));
  memset(&m_ai3ao_crop, 0, sizeof(ai3ao_t));

  return MTRUE;
}

int32_t Ai3aMgr::Config(const ai3a_config_info_t& ai3a_config_info) {
  // reset output buffer
  memset(&m_rAIInfo, 0, sizeof(AIInfo_T));
  memset(&m_rP1GGM_AEInfo, 0, sizeof(p1ggm_ae_info_t));
  memset(&m_rAWBStatInfo, 0, sizeof(AWB_STAT_INFO_T));
  memset(&m_rP1GGMsetting, 0, sizeof(P1GGM_SETTING_T));
  memset(&m_rAIAWBInfo, 0, sizeof(AIAWB_INFO_T));
  m_rAIAWBInfo.p_sa_buf = NULL;
  m_rAIAWBInfo.p_ga_buf = NULL;
  m_rAIAWBInfo.fs_output.fs_buf = NULL;
  for (int32_t i = 0; i < AIFA_MAX_FD_SUPPORT; i++) {
    m_rAIAWBInfo.fs_output.fs_r_buf[i] = NULL;
    m_rAIAWBInfo.fs_output.fs_g_buf[i] = NULL;
    m_rAIAWBInfo.fs_output.fs_b_buf[i] = NULL;
    m_rAIAWBInfo.fs_output.fs_y_buf[i] = NULL;
  }

  for (int idx = 0; idx < P1GGM_TBL_SIZE; idx++) {
    m_rP1GGMsetting.i4GGMtable[idx] =
    g_def_p1ggm_nvram.curve_param.enc_nvram_p1ggm[0][idx];
  }

  m_i4AovEnable = ai3a_config_info.aov_enable;
  m_i4tg_size_w = ai3a_config_info.tg_size_w;
  m_i4tg_size_h = ai3a_config_info.tg_size_h;

  m_ai3ao_crop.crop_rect_x = 0;
  m_ai3ao_crop.crop_rect_width = m_i4tg_size_w;
  m_ai3ao_crop.crop_rect_y = 0;
  m_ai3ao_crop.crop_rect_height = m_i4tg_size_h;

  // set sensor orientation and facing
  Ori_T ori = {};
  ori.i4SensorOrientation = ai3a_config_info.sensor_ori;
  ori.i4Facing = ai3a_config_info.facing;
  setOriInfo(ori);

  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()][%d] aov_en(%d) [TG] w/h(%d/%d)"
    "sensor_ori(%d) sensor_facing(%d)",
    __FUNCTION__, m_i4sensor_idx, m_i4AovEnable,
    m_i4tg_size_w, m_i4tg_size_h, m_i4SensorRot, m_i4SensorFacing);

  return MTRUE;
}

int32_t Ai3aMgr::LightWeightReConfig(
  const ai3a_config_info_t& ai3a_config_info) {
  m_i4tg_size_w = ai3a_config_info.tg_size_w;
  m_i4tg_size_h = ai3a_config_info.tg_size_h;

  m_ai3ao_crop.crop_rect_x = 0;
  m_ai3ao_crop.crop_rect_width = m_i4tg_size_w;
  m_ai3ao_crop.crop_rect_y = 0;
  m_ai3ao_crop.crop_rect_height = m_i4tg_size_h;

  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()][%d][TG] w/h(%d/%d)",
    __FUNCTION__, m_i4sensor_idx, m_i4tg_size_w, m_i4tg_size_h);

  return MTRUE;
}

int32_t Ai3aMgr::SetParam(const ai3a_input_info_t& ai3a_input_info) {
  setMaxFPS(ai3a_input_info.max_fps);
  m_fd_enable = ai3a_input_info.fd_enable;
  m_faces = ai3a_input_info.faces;
  m_i4tg_size_w = ai3a_input_info.tg_size_w;
  m_i4tg_size_h = ai3a_input_info.tg_size_h;

  setFDInfo(m_faces, m_i4tg_size_w, m_i4tg_size_h);

  return MTRUE;
}

int32_t Ai3aMgr::DoCalculation(const ai3a_calc_info_t& ai3a_calc_info) {
  // reset aithread run status
  aisa_thrd.run_status = 0;
  aiga_thrd.run_status = 0;
  aifs_thrd.run_status = 0;

  AIInfo_T rAIInfo = {0};
  rAIInfo.i4SensorDev = ai3a_calc_info.sensor_idx;
  rAIInfo.i4SensorIdx = ai3a_calc_info.sensor_idx;
  rAIInfo.i4MasterIdx = ai3a_calc_info.master_idx;
  rAIInfo.u4MagicNum = ai3a_calc_info.magic_num;
  rAIInfo.u4ISO = ai3a_calc_info.iso;
  rAIInfo.ga_sp = ai3a_calc_info.aao_info.sp;
  rAIInfo.fa_sp = ai3a_calc_info.aao_info.sp;
  setExposureTime(ai3a_calc_info.exposure_time);

  // Set cache info
  aiga_thrd.cache_enable = ai3a_calc_info.cache_enable;
  aiga_thrd.cache_hit = ai3a_calc_info.cache_hit;

  // Determine AI feature FPS by APU query (cap or pv)
  if (aiga_thrd.state == AI3A_STATE_READY) {
    AAA_TRACE_D("AIGA_getQueueLen");
    m_i4queueLen = ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
                   ->getQueueLen(AI3A_THREAD_E2E, m_pAimember);
    AAA_TRACE_END_D;
  } else if (aisa_thrd.state == AI3A_STATE_READY) {
    AAA_TRACE_D("AISA_getQueueLen");
    m_i4queueLen = ThreadAI3A::getInstance(m_pThreadAI3A_Seg)
                   ->getQueueLen(AI3A_THREAD_SEG, m_pParam);
    AAA_TRACE_END_D;
  } else if (aiga_thrd.state == AI3A_STATE_READY) {
    AAA_TRACE_D("AIFS_getQueueLen");
    m_i4queueLen = ThreadAI3A::getInstance(m_pThreadAI3A_FS)
                   ->getQueueLen(AI3A_THREAD_FS, m_pAifsmember);
    AAA_TRACE_END_D;
  }

  // Set P1GGM
  AAA_TRACE_D("set_P1GGM");
  setP1GGMInfo(ai3a_calc_info.p1ggm_info);
  AAA_TRACE_END_D;

  // AI3AO crop info
  int32_t pitch = 0;
  int32_t qbin_ratio = 0;
  qbin_ratio = m_i4tg_size_w / ai3a_calc_info.aao_info.aao_size_w;

  pitch = ai3a_calc_info.aao_info.aao_size_w /
    ai3a_calc_info.aao_info.window_num_x;
  m_ai3ao_crop.crop_rect_x = ((ai3a_calc_info.aao_info.aao_size_w -
    (pitch * ai3a_calc_info.aao_info.window_num_x)) / 2) * qbin_ratio;
  m_ai3ao_crop.crop_rect_width = pitch * ai3a_calc_info.aao_info.window_num_x
    * qbin_ratio;

  pitch = ai3a_calc_info.aao_info.aao_size_h /
    ai3a_calc_info.aao_info.window_num_y;
  m_ai3ao_crop.crop_rect_y = (ai3a_calc_info.aao_info.aao_size_h -
    (pitch * ai3a_calc_info.aao_info.window_num_y)) / 2;
  m_ai3ao_crop.crop_rect_height = pitch * ai3a_calc_info.aao_info.window_num_y;

  // crop setting should be <= tg size
  if ((m_ai3ao_crop.crop_rect_x + m_ai3ao_crop.crop_rect_width)
      > m_i4tg_size_w) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][%d] change ai3ao crop x/w: (%d/%d)->(%d/%d)",
      __FUNCTION__, m_i4sensor_idx,
      m_ai3ao_crop.crop_rect_x, m_ai3ao_crop.crop_rect_width,
      0, m_i4tg_size_w);

    m_ai3ao_crop.crop_rect_x = 0;
    m_ai3ao_crop.crop_rect_width = m_i4tg_size_w;
  }

  if ((m_ai3ao_crop.crop_rect_y + m_ai3ao_crop.crop_rect_height)
      > m_i4tg_size_h) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][%d] change ai3ao crop y/h: (%d/%d)->(%d/%d)",
      __FUNCTION__, m_i4sensor_idx,
      m_ai3ao_crop.crop_rect_y, m_ai3ao_crop.crop_rect_height,
      0, m_i4tg_size_h);

    m_ai3ao_crop.crop_rect_y = 0;
    m_ai3ao_crop.crop_rect_height = m_i4tg_size_h;
  }

  AI3A_LOG_IF(m_i4DgbLog,
     "[%s()][%d][tg] w/h(%d/%d) [aao] w/h(%d/%d) windownum(%d/%d)",
     __FUNCTION__, m_i4sensor_idx,
     m_i4tg_size_w, m_i4tg_size_h,
     ai3a_calc_info.aao_info.aao_size_w, ai3a_calc_info.aao_info.aao_size_h,
     ai3a_calc_info.aao_info.window_num_x,
     ai3a_calc_info.aao_info.window_num_y);

  // AISA
  rAIInfo.ai3ao_id = ai3a_calc_info.seg_info.ai3ao_req_id;
  rAIInfo.p_sa_buf =
    (unsigned char*)(ai3a_calc_info.seg_info.ai3ao_buf);
  rAIInfo.vpubuff_info.crzo_fd = ai3a_calc_info.seg_info.ai3ao_fd;
  rAIInfo.rCRZCfg.crop_rect_x = ai3a_calc_info.seg_info.ai3ao_cfg.crop_rect_x;
  rAIInfo.rCRZCfg.crop_rect_y = ai3a_calc_info.seg_info.ai3ao_cfg.crop_rect_y;
  rAIInfo.rCRZCfg.crop_rect_width =
   ai3a_calc_info.seg_info.ai3ao_cfg.crop_rect_width;
  rAIInfo.rCRZCfg.crop_rect_height =
   ai3a_calc_info.seg_info.ai3ao_cfg.crop_rect_height;
  rAIInfo.i4windownum_x = ai3a_calc_info.aao_info.window_num_x;
  rAIInfo.i4windownum_y = ai3a_calc_info.aao_info.window_num_y;
  rAIInfo.aao_magic_num = ai3a_calc_info.aao_info.aao_magic_num;

  AAA_TRACE_D("setYUVInfo");
  setYUVInfo(reinterpret_cast<unsigned char*>(rAIInfo.p_sa_buf), rAIInfo);
  AAA_TRACE_END_D;

  // AIGA
  // preprocess(&ai3a_calc_info.aao_info.hls_raw_data->aao);

  rAIInfo.p_aimember = m_pAimember;
  rAIInfo.i4aaoStride = ai3a_calc_info.aao_info.aao_stride;
  rAIInfo.i4linearmode = ai3a_calc_info.aao_info.linear_mode;
  for (int32_t idx = 0; idx < 28; idx++) {
        rAIInfo.sensorcal[idx] = m_sensorcal[idx];
  }
  rAIInfo.hls_aao = const_cast<aao_raw_data*>
    (&ai3a_calc_info.aao_info.hls_raw_data->aao);
  AAA_TRACE_D("setAAOInfo");
  setAAOInfo(NULL, rAIInfo);
  AAA_TRACE_END_D;

  // AIFS
  rAIInfo.fd_enable = m_fd_enable;
  rAIInfo.faces = m_faces;
  rAIInfo.tg_size_w = m_i4tg_size_w;
  rAIInfo.tg_size_h = m_i4tg_size_h;
  rAIInfo.fd_area = reinterpret_cast<void*>(fd_area);
  rAIInfo.fd_area_cnt = m_fd_area_cnt;
  rAIInfo.genderNum = m_genderNum;
  rAIInfo.poseNum = m_poseNum;
  rAIInfo.landmarkNum = m_landmarkNum;
  rAIInfo.hls_aao = const_cast<aao_raw_data*>
    (&ai3a_calc_info.aao_info.hls_raw_data->aao);
  rAIInfo.stat_size = sizeof(aao_raw_data);
  rAIInfo.aao_magic_num = ai3a_calc_info.aao_info.aao_magic_num;
  rAIInfo.p_fs_buf =
    (unsigned char*)(ai3a_calc_info.seg_info.ai3ao_buf);
  AAA_TRACE_D("setFSInfo");
  setFSInfo(reinterpret_cast<unsigned char*>(rAIInfo.p_fs_buf), rAIInfo);
  AAA_TRACE_END_D;

  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s()][%d]fd_enable(%d) fd_area_cnt(%d) fd_area(%p/%p) cv(%d)"
    " hls_aao(%p) aao_magicnum(%d) "
    "[AI3AO crop] x/y(%d/%d) w/h(%d/%d) "
    "[thrd_run_status] sa/ga/fs (%d/%d/%d)",
    __FUNCTION__, m_i4sensor_idx,
    m_fd_enable, rAIInfo.fd_area_cnt, rAIInfo.fd_area,
    &fd_area, fd_area[0].landmark_cv,
    rAIInfo.hls_aao, rAIInfo.aao_magic_num,
    m_ai3ao_crop.crop_rect_x, m_ai3ao_crop.crop_rect_y,
    m_ai3ao_crop.crop_rect_width, m_ai3ao_crop.crop_rect_height,
    aisa_thrd.run_status, aiga_thrd.run_status, aifs_thrd.run_status);

  return MTRUE;
}

int32_t Ai3aMgr::GetResult(std::vector<uint8_t>* const output) {
  output->resize(sizeof(ai3a_output_info));
  auto p = reinterpret_cast<ai3a_output_info*>(output->data());

  p->sensor_idx = m_i4sensor_idx;

  // P1GGM setting
  memcpy(&(p->ai3a_isp_info.ggm_table), &m_rP1GGMsetting.i4GGMtable,
         sizeof(p->ai3a_isp_info.ggm_table));

  // sa output
  {
    std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);
    p->sa_output.sa_enable = m_rAIAWBInfo.i4SAenable;
    p->sa_output.sa_req_id = m_rAIAWBInfo.u4MagicNum_SA;
    p->sa_output.orientation = m_rAIAWBInfo.i4orientation;
    p->sa_output.sa_buf = m_rAIAWBInfo.p_sa_buf;
    p->sa_output.sa_bufsize = m_rAIAWBInfo.i4sa_bufsize;
    p->sa_output.sa_dumpsize = m_rAIAWBInfo.i4sa_dumpsize;
    p->sa_output.sa_output_valid = m_rAIAWBInfo.i4OutputValid;
    p->sa_output.aao_magic_num = m_rAIAWBInfo.aao_magic_num;
  }

  // ga output
  {
    std::lock_guard<std::mutex> autoLock(aiga_thrd.state_mtx);
    p->ga_output.ga_enable = m_rAIAWBInfo.i4GAenable;
    p->ga_output.ga_req_id = m_rAIAWBInfo.u4MagicNum_GA;
    p->ga_output.ga_buf = m_rAIAWBInfo.p_ga_buf;
    p->ga_output.ga_bufsize = m_rAIAWBInfo.i4ga_bufsize;
  }

  // fs output
  {
    std::lock_guard<std::mutex> autoLock(aifs_thrd.state_mtx);
    p->fs_output = m_rAIAWBInfo.fs_output;
  }

  // AI3AO info
  std::lock_guard<std::mutex> autoLock(m_AI3AO_Mtx);
  /*
  if (ai3ao_release_id.empty() != TRUE) {
    p->ai3ao_info.ai3ao_release_id.assign(ai3ao_release_id.begin(),
                                       ai3ao_release_id.end());
    ai3ao_release_id.clear();
  } else {
    p->ai3ao_info.ai3ao_release_id.push_back(0);
  }*/
  p->ai3ao_info.ai3ao_release_id = {0};
  if (ai3ao_release_id.empty() != TRUE) {
    int32_t i = 0;
    std::vector<uint64_t>::iterator it_i;
    for (it_i = ai3ao_release_id.begin(); it_i != ai3ao_release_id.end();
       it_i++) {
      p->ai3ao_info.ai3ao_release_id[i] = *it_i;
      i = i + 1;
      if (i >= AI3AO_DEPTH) {
        AI3A_LOG_LV(AI3A_LOG_LV1,
        "[%s()][%d] ai3ao_release_id array is not enough",
        __FUNCTION__, m_i4sensor_idx);
        break;
      }
    }
    ai3ao_release_id.clear();
  }

  if ((m_ai3ao_crop.crop_rect_width < AI3AO_WIDTH) ||
      (m_ai3ao_crop.crop_rect_height < AI3AO_HEIGHT)) {
    p->ai3ao_info.ai3ao_cfg.crop_rect_x = m_ai3ao_crop.crop_rect_x = 0;
    p->ai3ao_info.ai3ao_cfg.crop_rect_y = m_ai3ao_crop.crop_rect_y = 0;
    p->ai3ao_info.ai3ao_cfg.crop_rect_width = m_ai3ao_crop.crop_rect_width
      = m_i4tg_size_w;
    p->ai3ao_info.ai3ao_cfg.crop_rect_height = m_ai3ao_crop.crop_rect_height
      = m_i4tg_size_h;
  } else {
    p->ai3ao_info.ai3ao_cfg.crop_rect_x = m_ai3ao_crop.crop_rect_x;
    p->ai3ao_info.ai3ao_cfg.crop_rect_y = m_ai3ao_crop.crop_rect_y;
    p->ai3ao_info.ai3ao_cfg.crop_rect_width = m_ai3ao_crop.crop_rect_width;
    p->ai3ao_info.ai3ao_cfg.crop_rect_height = m_ai3ao_crop.crop_rect_height;
  }

  AI3A_LOG_LV(AI3A_LOG_LV1,
   "[%s()][%d][SA] enable(%d) magicnum(%d) aao_magicnum(%d) "
   "ori(%d) buf(%p) "
   "bufsize(%d) dumpsize(%d) output_valid(%d) "
   "[GA] enable(%d) magicnum(%d)"
   " buf(%p) bufsize(%d) "
   "[FS] enable(%d) magicnum(%d) aaoMagicnum(%d) "
   "ori(%d) buf(%p) "
   "bufsize(%d) dumpsize(%d) output_valid(%d) fs_count(%d)"
   "buf[0]r/g/b/y(%p/%p/%p/%p) "
   "buf[1]r/g/b/y(%p/%p/%p/%p) "
   "buf[2]r/g/b/y(%p/%p/%p/%p) "
   "labelsize(%d)"
   "[AI3AO_crop] x/y(%d/%d) w/h(%d/%d) "
   "[AI3AO release id] (%#lx/%#lx/%#lx/%#lx/%#lx/%#lx/%#lx/%#lx)",
   __FUNCTION__, m_i4sensor_idx,
   p->sa_output.sa_enable, p->sa_output.sa_req_id, p->sa_output.aao_magic_num,
   p->sa_output.orientation, p->sa_output.sa_buf,
   p->sa_output.sa_bufsize, p->sa_output.sa_dumpsize,
   p->sa_output.sa_output_valid,
   p->ga_output.ga_enable, p->ga_output.ga_req_id,
   p->ga_output.ga_buf, p->ga_output.ga_bufsize,
   p->fs_output.fs_enable, p->fs_output.fs_req_id, p->fs_output.aao_magic_num,
   p->fs_output.orientation, p->fs_output.fs_buf,
   p->fs_output.fs_bufsize, p->fs_output.fs_dumpsize,
   p->fs_output.fs_output_valid, p->fs_output.fs_count,
   p->fs_output.fs_r_buf[0], p->fs_output.fs_g_buf[0],
   p->fs_output.fs_b_buf[0], p->fs_output.fs_y_buf[0],
   p->fs_output.fs_r_buf[1], p->fs_output.fs_g_buf[1],
   p->fs_output.fs_b_buf[1], p->fs_output.fs_y_buf[1],
   p->fs_output.fs_r_buf[2], p->fs_output.fs_g_buf[2],
   p->fs_output.fs_b_buf[2], p->fs_output.fs_y_buf[2],
   p->fs_output.fs_labelsize,
   p->ai3ao_info.ai3ao_cfg.crop_rect_x,
   p->ai3ao_info.ai3ao_cfg.crop_rect_y,
   p->ai3ao_info.ai3ao_cfg.crop_rect_width,
   p->ai3ao_info.ai3ao_cfg.crop_rect_height,
   p->ai3ao_info.ai3ao_release_id[0],
   p->ai3ao_info.ai3ao_release_id[1],
   p->ai3ao_info.ai3ao_release_id[2],
   p->ai3ao_info.ai3ao_release_id[3],
   p->ai3ao_info.ai3ao_release_id[4],
   p->ai3ao_info.ai3ao_release_id[5],
   p->ai3ao_info.ai3ao_release_id[6],
   p->ai3ao_info.ai3ao_release_id[7]);

  AI3A_LOG_IF(m_i4DgbLog,
    "[%s()]m_rP1GGMsetting.i4GGMtable [64] %d [128] %d, "
    "ai3a_isp_info.ggm_table[64] %d [128] %d", __FUNCTION__,
    m_rP1GGMsetting.i4GGMtable[64], m_rP1GGMsetting.i4GGMtable[128],
    p->ai3a_isp_info.ggm_table[64], p->ai3a_isp_info.ggm_table[128]);

  // check buf for NDD dump
  if (p->sa_output.sa_buf == NULL) {
    p->sa_output.sa_buf = &(default_dump);
    p->sa_output.sa_dumpsize = sizeof(int32_t);
  }
  if (p->ga_output.ga_buf == NULL) {
    p->ga_output.ga_buf = &(default_dump);
    p->ga_output.ga_bufsize = sizeof(int32_t);
  }
  if (p->fs_output.fs_buf == NULL) {
    p->fs_output.fs_buf = &(default_dump);
    p->fs_output.fs_dumpsize = sizeof(int32_t);
  }

  AI3A_LOG_IF(m_i4DbgCatEnable, "[CAT][AWB] sensor_index:%d ResultP1GGM_64:%d "
    "ResultP1GGM_128:%d ResultGGM_64:%d ResultGGM_128:%d "
    "ResultOrientation:%d\n", m_i4sensor_idx,
    m_rP1GGMsetting.i4GGMtable[64], m_rP1GGMsetting.i4GGMtable[128],
    p->ai3a_isp_info.ggm_table[64], p->ai3a_isp_info.ggm_table[128],
    p->sa_output.orientation);

  return MTRUE;
}

int32_t Ai3aMgr::ManualSetOrientation(const int32_t enable,
                                           const int32_t orientation) {
  m_i4ManualOrientationEnable = enable;
  m_i4ManualOrientation = orientation;
  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s] enable:%d, orientation:%d\n", __FUNCTION__,
             m_i4ManualOrientationEnable, m_i4ManualOrientation);
  return MTRUE;
}

int32_t Ai3aMgr::ManualSetAIAWB(const int32_t manual, const int32_t enable) {
  m_i4ManualAIAWB = manual;
  aiga_thrd.runtime_enable = enable;
  aisa_thrd.runtime_enable = enable;
  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s] manual:%d, enable:%d\n", __FUNCTION__,
             manual, enable);
  return MTRUE;
}


int32_t Ai3aMgr::AI3ACtrl(EAI3Actrl_enum cmd, void* p_in, void* p_out) {
  return MTRUE;
}

int32_t Ai3aMgr::GetStaticInfo(ai3a_static_info* static_info) {
  int32_t aiseg_fo_enable = 0;
  getPropInt("vendor.debug.ai3a_flow.enable", &m_bAdbAIAWBenable,
   MTKCAM_AIAWB_SUPPORT);

  getPropInt("vendor.debug.aiseg.enable", &aiseg_fo_enable,
   MTKCAM_AISEG_SUPPORT);

  m_bAdbAIAWBenable = (aiseg_fo_enable > 0) ? (0) : (m_bAdbAIAWBenable);

  static_info->ai3a_enable = m_bAdbAIAWBenable;
  static_info->ai3ao_format = NSCam::eImgFmt_YUY2;
  static_info->ai3ao_depth = AI3AO_DEPTH;
  static_info->aiseg_width = AI3AO_WIDTH;
  static_info->aiseg_height = AI3AO_HEIGHT;
  static_info->aiseg_stride_size = AI3AO_WIDTH * 2;

  return MTRUE;
}

MBOOL Ai3aMgr::dumpBuf(char* fileName,
                       char* folderName,
                       void* pBuf,
                       MUINT32 u4Size) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret = 0;
  if (NULL == fp) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
              "fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AI3A_LOG("err = %d", err);
    return MFALSE;
  } else {
    ret = fwrite(reinterpret_cast<void*>(pBuf), 1, u4Size, fp);
    if (ret == MFALSE)
      AI3A_LOG("fwrite err = %d", ret);
    ret = fclose(fp);
    if (ret == MFALSE)
      return MFALSE;
    else
      return MTRUE;
  }
}

MBOOL Ai3aMgr::dumpAISA(char* fileName,
                        char* folderName,
                        void* pBuf,
                        MUINT32 u4Size) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret = 0;
  if (NULL == fp) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
              "fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AI3A_LOG_LV(AI3A_LOG_LV0, "err = %d", err);
    return MFALSE;
  } else {
    ret = fwrite(reinterpret_cast<void*>(pBuf), 1, u4Size, fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);
#if 0
    ret = fwrite(&m_rAIAWBInfo.u4MagicNum_SA, 1,
                 sizeof(m_rAIAWBInfo.u4MagicNum_SA), fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);
    ret = fwrite(&m_rAIAWBInfo.i4orientation, 1,
                 sizeof(m_rAIAWBInfo.i4orientation), fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);

    // compatible for 6s
    int32_t crop[DUMPINFO_SIZE] = {0};
    ret = fwrite(&crop, 1, (sizeof(int32_t))*DUMPINFO_SIZE, fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);

    ret = fwrite(&m_rAIAWBInfo.rCRZCfg.crop_rect, 1,
                 sizeof(m_rAIAWBInfo.rCRZCfg.crop_rect), fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);
    ret = fwrite(&m_rAIAWBInfo.rCRZCfg.dst_size, 1,
                 sizeof(m_rAIAWBInfo.rCRZCfg.dst_size), fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);
    ret = fwrite(&m_rAIAWBInfo.rCRZCfg.img_size, 1,
                 sizeof(m_rAIAWBInfo.rCRZCfg.img_size), fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);

    ret = fwrite(&m_rAIAWBInfo.rRRZCfg.crop_rect, 1,
                 sizeof(m_rAIAWBInfo.rRRZCfg.crop_rect), fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);
    ret = fwrite(&m_rAIAWBInfo.rRRZCfg.dst_size, 1,
                 sizeof(m_rAIAWBInfo.rRRZCfg.dst_size), fp);
    if (ret == MFALSE)
      AI3A_LOG_LV(AI3A_LOG_LV0, "fwrite err = %d", ret);
#endif
    ret = fclose(fp);
    if (ret == MFALSE)
      return MFALSE;
    else
      return MTRUE;
  }
}

MBOOL Ai3aMgr::setP1GGMInfo(const p1ggm_ae_info_t& rP1GGM_AEinfo) {
  if ((aisa_thrd.enable) || (aifs_thrd.enable)) {
    AI3A_LOG_IF(m_i4DgbLog,
        "[%s()][P1GGM_AEinfo] i4LightValue_x10 = %d, i2FlareOffset = %d, "
        "ae_stable = %d, ev_ratio = %d, delta_idx = %d,"
        " m_pP1ggmParam = %p\n",
        __FUNCTION__, rP1GGM_AEinfo.light_value_x10, rP1GGM_AEinfo.flare_offset,
        rP1GGM_AEinfo.ae_stable, rP1GGM_AEinfo.ev_ratio,
        rP1GGM_AEinfo.delta_idx, m_pP1ggmParam);
  } else {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] P1GGM disable due to AISEG_Enable(%d)", __FUNCTION__,
     aisa_thrd.enable);
    return MTRUE;
  }

  p1ggm_runtime_info_t runtime_info;
  memset(&runtime_info, 0, sizeof(p1ggm_runtime_info_t));
  runtime_info.ae_stable = rP1GGM_AEinfo.ae_stable;
  runtime_info.ev_delta_index = rP1GGM_AEinfo.delta_idx;
  runtime_info.ev_ratio = rP1GGM_AEinfo.ev_ratio;
  runtime_info.flare_offset = rP1GGM_AEinfo.flare_offset;
  memcpy(runtime_info.histogram, rP1GGM_AEinfo.histogram,
         sizeof(MUINT32) * P1GGM_AE_HISTOGRAM_BIN);
  runtime_info.lv = rP1GGM_AEinfo.light_value_x10;
  runtime_info.backlight_prob = 0;  // rP1GGM_AEinfo.u4BacklightProb;
  runtime_info.night_prob = 0;      // rP1GGM_AEinfo.u4NightProb;

#if 0
    for (MINT i = 0; i < P1GGM_HIST_BIN ; i++)
        AI3A_LOG_IF(m_i4DgbLog, "[%s()] runtime_info.histogram[%d]=%d ",
        __FUNCTION__, i,  runtime_info.histogram[i]);
#else
    AI3A_LOG_IF(m_i4DgbLog, "[%s()] runtime_info.histogram[64]=%d,"
                            " runtime_info.histogram[128]=%d",
    __FUNCTION__, runtime_info.histogram[64], runtime_info.histogram[128]);
#endif

  if (m_pP1ggmParam != MNULL) {
    p1ggm_output_t* pp1ggm_out;
    pp1ggm_out =
        reinterpret_cast<p1ggm_output_t*>(malloc(sizeof(p1ggm_output_t)));


    if (pp1ggm_out != NULL) {
      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("p1ggm_run");

      eP1GGM_RETURN_CODE ret = eP1GGM_RETURN_NONE;
      ret = p1ggm_run(runtime_info, m_pP1ggmParam, pp1ggm_out);

      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;

      if (ret != eP1GGM_RETURN_SUCCESS) {
        AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()] p1ggm_run return(%d)",
        __FUNCTION__, ret);
      }

      memcpy(m_rP1GGMsetting.i4GGMtable, pp1ggm_out->lut,
             sizeof(int) * P1GGM_TBL_SIZE);
#if 0
        for (MINT i = 0; i < P1GGM_TBL_SIZE ; i++)
            AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()] pp1ggm_out->lut[%d] = %d,"
            "i4GGMtable[%d]=%d ", __FUNCTION__, i, pp1ggm_out->lut[i], i,
            m_rP1GGMsetting.i4GGMtable[i]);
#else
      AI3A_LOG_IF(m_i4DgbLog,
                  "[%s()]pp1ggm_out->lut[64]=%d, pp1ggm_out->lut[128]=%d, "
                  "i4GGMtable[64]=%d, i4GGMtable[64]=%d",
                  __FUNCTION__, pp1ggm_out->lut[64], pp1ggm_out->lut[128],
                  m_rP1GGMsetting.i4GGMtable[64],
                  m_rP1GGMsetting.i4GGMtable[128]);
#endif
      free(pp1ggm_out);
    }
  } else {
    AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()] m_pP1ggmParam is NULL", __FUNCTION__);
  }
  return MTRUE;
}

MBOOL Ai3aMgr::setYUVInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo) {
  MINT32 SrcSize = 0;
  m_rAIInfo_Runtime = rAIInfo;
  SrcSize = m_i4ai3ao_size_w * m_i4ai3ao_size_h * 2;
  aisa_thrd.run_status = 2;

  AI3A_LOG_IF(m_i4DgbLog,
    "[%s()][%d] MagicNum = %d, m_i4SkipFrame_SA = %d,m_i4MasterIdx = %d, "
    "AISA_state = %d, SrcSize(%d), ImgSize(%d)\n",
    __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx, m_rAIInfo_Runtime.u4MagicNum,
    aisa_thrd.skipframe, m_rAIInfo_Runtime.i4MasterIdx,
    aisa_thrd.state, SrcSize, m_i4ai3ao_size_w * m_i4ai3ao_size_h * 2);

  // dump CRZO
  if (m_i4DumpCrzoEnable) {
    static MUINT32 count = 0;
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];
    MINT32 ret = 0;

    strncpy(folderName, "/data/vendor/camera_dump/crzo", FILE_NAME_SIZE);
    ret = snprintf(fileName, sizeof(fileName),
                   "/data/vendor/camera_dump/crzo/crzo_%d_%d.raw", count++,
                   m_rAIInfo_Runtime.u4MagicNum);
    if (ret >= 0) {
      if (dumpBuf(fileName, folderName, reinterpret_cast<void*>(yuvBuf),
                  SrcSize)) {
        AI3A_LOG_LV(AI3A_LOG_LV0, "[dump crzo] %s\n", fileName);
      }
    }
  }

  AI3AO_used(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

  if (aisa_thrd.state == AI3A_STATE_INIT_FAIL) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s] crzo callback (magicNum %d) - AISA init fail!\n",
      __FUNCTION__, m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (aisa_thrd.state == AI3A_STATE_WAIT_UNINIT) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s] crzo callback (magicNum %d) - AISA wait uninit!\n",
      __FUNCTION__, m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (aisa_thrd.state == AI3A_STATE_UNINIT) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s] crzo callback (magicNum %d) - AISA uninit!\n",
      __FUNCTION__, m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  }

  if ((!aisa_thrd.enable) || aisa_thrd.adb_disable) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s] crzo callback (magicNum %d) - AISA disable\n", __FUNCTION__,
      m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  }

  if (m_rAIInfo_Runtime.i4SensorIdx != m_rAIInfo_Runtime.i4MasterIdx) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - AISA skip ! i4SensorIdx = %d,"
      " m_i4MasterIdx = %d \n", __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
    m_rAIInfo_Runtime.u4MagicNum, m_rAIInfo_Runtime.i4SensorIdx,
    m_rAIInfo_Runtime.i4MasterIdx);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (aisa_thrd.skipframe > 0) {
    aisa_thrd.skipframe--;
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) Skip frame :m_i4MasterIdx = %d, "
      "SkipFrame_SA = %d\n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum, m_rAIInfo_Runtime.i4MasterIdx,
      aisa_thrd.skipframe);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (m_rAIInfo_Runtime.u4MagicNum <= 0) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - no request\n", __FUNCTION__,
      m_rAIInfo_Runtime.i4SensorIdx, m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  }

  // calculte orientation
  if (!m_i4ManualOrientationEnable) {
    MINT32 orientation = 0;
    calculateRotateDegree(orientation);
    m_rAIInfo_Runtime.i4Orientation = orientation;
  } else {
    m_rAIInfo_Runtime.i4Orientation = m_i4ManualOrientation;
  }

  m_rAIInfo_Runtime.p_param = m_pParam;
  m_rAIInfo_Runtime.p_aifs_member = m_pAifsmember;
  m_yuvBuf = yuvBuf;
  {
    std::lock_guard<std::mutex> autoLock(m_AI3A_Mtx);
    m_rAIInfo = m_rAIInfo_Runtime;
  }

  if ((aisa_thrd.state == AI3A_STATE_READYTOINIT) ||
      (aisa_thrd.state == AI3A_STATE_INIT)) {
    m_rAIInfo_Runtime.eSaState = AI3A_STATE_INIT;

    AI3A_LOG_LV(AI3A_LOG_LV0,
     "[%s()][AI3A_STATE_INIT][%d] MagicNum(%d) p_param(%p) m_pAifsmember(%p)"
     " orientation(%d) - crzo callback (magicNum %d)\n",
     __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
     m_rAIInfo_Runtime.u4MagicNum, m_rAIInfo_Runtime.p_param,
     m_rAIInfo_Runtime.p_aifs_member,
     m_rAIInfo_Runtime.i4Orientation, m_rAIInfo_Runtime.u4MagicNum);

    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    m_rAIAWBInfo.i4SAenable = aisa_thrd.runtime_enable;
    m_rAIInfo_Runtime.i4SA_model = m_i4SA_model;
    aisa_thrd.run_status = 1;
    m_rAIInfo_Runtime.eSaState = aisa_thrd.state = AI3A_STATE_PROCESS;

    m_pThreadAI3A_Seg = ThreadAI3A::createInstance(
        m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo_Runtime, m_rAWBStatInfo);
    ThreadAI3A::getInstance(m_pThreadAI3A_Seg)
        ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo_Runtime, m_rAWBStatInfo);

    aisa_thrd.dropframe = 0;
  } else if (aisa_thrd.state == AI3A_STATE_READY) {
    // change fps when capture
    if (aisa_thrd.queue_len  != m_i4queueLen) {
      aisa_thrd.queue_len = m_i4queueLen;
      if (m_i4queueLen == 0) {
        // capture
        aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aisa_thrd.cap_fps);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()][In capture - change fps] SkipFrame = %d  \n",
          __FUNCTION__, aisa_thrd.skipframe_ref);
      } else {
        aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aisa_thrd.pv_fps);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()][In preview - change fps] SkipFrame = %d  \n",
          __FUNCTION__, aisa_thrd.skipframe_ref);
      }
    }

    AI3A_LOG_IF(m_i4DgbLog, "[%s()] QueueLen = %d, m_i4SkipFrame = %d",
                __FUNCTION__, m_i4queueLen, aisa_thrd.skipframe_ref);
    aisa_thrd.skipframe = aisa_thrd.skipframe_ref;

    // check if runtime disable or not
    if (!m_i4ManualAIAWB) {
      getAi3aRuntimeEnable(aisa_thrd, m_rAIInfo_Runtime);
    }
    m_rAIAWBInfo.i4SAenable = aisa_thrd.runtime_enable;

    if (aisa_thrd.runtime_enable == 0) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_READY][%d] Runtime disable - MagicNum = %d,"
        " p_param = %p, orientation = %d, m_i4SA_bufIndex = %d, "
        "p_sa_buf = %p - crzo callback (magicNum %d)\n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_param,
        rAIInfo.i4Orientation, m_i4SA_bufIndex, m_rAIInfo_Runtime.p_sa_buf,
        m_rAIInfo_Runtime.u4MagicNum);
      m_rAIAWBInfo.i4OutputValid = 0;
      AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);
      return MTRUE;
    }

    if (yuvBuf == NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_READY][%d] crzobuff is NULL - MagicNum = %d,"
        " p_param = %p, orientation = %d, m_i4SA_bufIndex = %d,"
        " p_sa_buf = %p - crzo callback (magicNum %d)\n",
        __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum, rAIInfo.p_param,
        rAIInfo.i4Orientation, m_i4SA_bufIndex, m_rAIInfo_Runtime.p_sa_buf,
        m_rAIInfo_Runtime.u4MagicNum);
      AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);
      return MTRUE;
    }

    if (m_rAIInfo_Runtime.p_param == NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_READY][%d] p_param is NULL - MagicNum = %d,"
        " p_param = %p, orientation = %d, m_i4SA_bufIndex = %d, "
        "p_sa_buf = %p - crzo callback (magicNum %d)\n",
        __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
        m_rAIInfo_Runtime.u4MagicNum, m_rAIInfo_Runtime.p_param,
        m_rAIInfo_Runtime.i4Orientation, m_i4SA_bufIndex,
        m_rAIInfo_Runtime.p_sa_buf, m_rAIInfo_Runtime.u4MagicNum);
      AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

      return MTRUE;
    }

    m_rAIInfo_Runtime.eSaState = aisa_thrd.state = AI3A_STATE_RUN;
    memset(m_AISA_OutBuf[m_i4SA_bufIndex], '\0', m_i4SA_dumpSize);
    m_rAIInfo_Runtime.p_sa_buf = m_AISA_OutBuf[m_i4SA_bufIndex];
    m_i4SA_bufIndex = (m_i4SA_bufIndex + 1) % AIOUTPUT_BUF_NUM;
    m_rAIInfo_Runtime.i4DumpdbgEnable = m_i4DumpdbgEnable;

    m_rAIInfo_Runtime.vpubuff_info.crzobuff = yuvBuf;

    m_rAIInfo_Runtime.vpubuff_info.pp_fd = vpubuff_info.pp_fd;
    m_rAIInfo_Runtime.vpubuff_info.ppbuff = (unsigned char*)vpubuff_info.ppbuff;
    m_rAIInfo_Runtime.vpubuff_info.ion_drv_handle = vpubuff_info.ion_drv_handle;
    aisa_thrd.run_status = 1;

    AI3A_LOG_IF(m_i4DgbLog,
                "[%s()][AI3A_STATE_READY] vpubuf info: crzo_df=%d, "
                "crzobuff=%p, pp_fd=%d, ppbuff=%p , handle=%d",
                __FUNCTION__, m_rAIInfo_Runtime.vpubuff_info.crzo_fd,
                m_rAIInfo_Runtime.vpubuff_info.crzobuff,
                m_rAIInfo_Runtime.vpubuff_info.pp_fd,
                m_rAIInfo_Runtime.vpubuff_info.ppbuff,
                m_rAIInfo_Runtime.vpubuff_info.ion_drv_handle);

    AI3A_LOG_IF(m_i4DgbLog,
      "[%s()][AI3A_STATE_READY][%d] MagicNum = %d, p_param = %p, orientation ="
      " %d, m_i4SA_bufIndex = %d, p_sa_buf = %p \n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum, m_rAIInfo_Runtime.p_param,
      m_rAIInfo_Runtime.i4Orientation, m_i4SA_bufIndex,
      m_rAIInfo_Runtime.p_sa_buf);

    ThreadAI3A::getInstance(m_pThreadAI3A_Seg)
        ->postCmd(yuvBuf, AI3A_THREAD_SEG, m_rAIInfo_Runtime, m_rAWBStatInfo);

    aisa_thrd.dropframe = 0;
  } else if ((aisa_thrd.state == AI3A_STATE_RUN) ||
             (aisa_thrd.state == AI3A_STATE_PROCESS)) {
    aisa_thrd.dropframe = aisa_thrd.dropframe + 1;
    AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][drop][%d] DropFrame = %d, MagicNum = %d, p_param = %p, "
        "orientation = %d - crzo callback (magicNum %d)\n",
        __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
        aisa_thrd.dropframe, m_rAIInfo_Runtime.u4MagicNum,
        m_rAIInfo_Runtime.p_param, m_rAIInfo_Runtime.i4Orientation,
        m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);
  }

  return MTRUE;
}

MBOOL Ai3aMgr::setAAOInfo(unsigned char* aaoBuf, AIInfo_T& rAIInfo) {
  aiga_thrd.run_status = 2;
  AI3A_LOG_IF(m_i4DgbLog,
      "[%s()][%d] MagicNum = %d, m_i4SkipFrame_GA = %d, MasterIdx = %d, "
      "AIGA_state = %d\n",
      __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum,
      aiga_thrd.skipframe, rAIInfo.i4MasterIdx, aiga_thrd.state);

  // m_bAIGADisable = property_get_int32("vendor.debug.aiga.disable", 0);
  if ((!aiga_thrd.enable) || aiga_thrd.adb_disable) {
    AI3A_LOG_LV(AI3A_LOG_LV0, "AIGA disable !\n");
    return MTRUE;
  }

  if (rAIInfo.i4SensorIdx != rAIInfo.i4MasterIdx) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "AIGA skip ! i4SensorIdx = %d, m_i4MasterIdx = %d  \n",
      rAIInfo.i4SensorIdx, rAIInfo.i4MasterIdx);
    return MTRUE;
  } else if (aiga_thrd.skipframe > 0) {
    aiga_thrd.skipframe--;
    AI3A_LOG_IF(m_i4DgbLog,
      "[%s()][%d] Skip frame : MagicNum = %d ,m_i4MasterIdx = %d, "
      "m_i4SkipFrame_GA = %d\n",
      __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum,
      rAIInfo.i4MasterIdx, aiga_thrd.skipframe);

    return MTRUE;
  }

  rAIInfo.p_aimember = m_pAimember;

  {
    std::lock_guard<std::mutex> autoLock(m_AI3A_Mtx);
    // m_rAIInfo = rAIInfo;
    m_rAIInfo.p_aimember = rAIInfo.p_aimember;
    m_rAIInfo.i4SensorDev = rAIInfo.i4SensorDev;
    m_rAIInfo.i4SensorIdx = rAIInfo.i4SensorIdx;
    m_rAIInfo.i4MasterIdx = rAIInfo.i4MasterIdx;
    m_rAIInfo.u4MagicNum = rAIInfo.u4MagicNum;
    m_rAIInfo.u4ISO = rAIInfo.u4ISO;
    m_rAIInfo.i4windownum_x = rAIInfo.i4windownum_x;
    m_rAIInfo.i4windownum_y = rAIInfo.i4windownum_y;
    m_rAIInfo.i4aaoStride = rAIInfo.i4aaoStride;
    m_rAIInfo.i4linearmode = rAIInfo.i4linearmode;
    for (int32_t idx = 0; idx < 28; idx++) {
      m_rAIInfo.sensorcal[idx] = rAIInfo.sensorcal[idx];
    }
  }

  if ((aiga_thrd.state == AI3A_STATE_READYTOINIT) ||
      (aiga_thrd.state == AI3A_STATE_INIT)) {
    rAIInfo.eGaState = AI3A_STATE_INIT;
    m_rAIAWBInfo.i4GAenable = aiga_thrd.enable;
    rAIInfo.i4GA_model = m_i4GA_model;

    AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_INIT][%d] MagicNum = %d, p_aimember = %p \n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_aimember);

    aiga_thrd.run_status = 1;
    rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_PROCESS;
    m_pThreadAI3A_E2E = ThreadAI3A::createInstance(NULL, AI3A_THREAD_E2E,
                                                   rAIInfo, m_rAWBStatInfo);
    ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
        ->postCmd(NULL, AI3A_THREAD_E2E, rAIInfo, m_rAWBStatInfo);
    aiga_thrd.skipframe = 0;
  } else if (aiga_thrd.state == AI3A_STATE_READY) {
    // check cache status for FPS change
    MINT32 cache_status = 0;
    if ((aiga_thrd.cache_enable == 1) && (aiga_thrd.cache_hit == 1)) {
      cache_status = 1;  // hit
    } else {
      cache_status = 0;  // not hit or not enabled
    }

    if (cache_status != aiga_thrd.cache_status) {
      aiga_thrd.cache_status = cache_status;
      aiga_thrd.queue_len = -1;
      if (aiga_thrd.cache_status == 1) {
        aiga_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, CACHE_FPS);
      }
    }

    if ((aiga_thrd.cache_status != 1) &&
        (aiga_thrd.queue_len != m_i4queueLen)) {
      aiga_thrd.queue_len = m_i4queueLen;
      if (m_i4queueLen == 0) {
        // capture
        aiga_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aiga_thrd.cap_fps);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()][In capture - change fps] m_i4SkipFrame = %d  \n",
          __FUNCTION__, aiga_thrd.skipframe_ref);
      } else {
      aiga_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aiga_thrd.pv_fps);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()][In preview - change fps] m_i4SkipFrame = %d  \n",
          __FUNCTION__, aiga_thrd.skipframe_ref);
      }
    }

    AI3A_LOG_IF(m_i4DgbLog, "[%s()] QueueLen = %d, m_i4SkipFrame = %d "
      "[cache] en/hit (%d/%d)",
      __FUNCTION__, m_i4queueLen, aiga_thrd.skipframe_ref,
      aiga_thrd.cache_enable, aiga_thrd.cache_hit);
      aiga_thrd.skipframe = aiga_thrd.skipframe_ref;

    // check if runtime disable or not
    if (!m_i4ManualAIAWB) {
      getAi3aRuntimeEnable(aiga_thrd, rAIInfo);
    }
    m_rAIAWBInfo.i4GAenable = aiga_thrd.runtime_enable;

    if (aiga_thrd.runtime_enable == 0) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_READY][%d] Runtime disable - MagicNum = %d, "
        "p_aimember = %p, m_i4GA_bufIndex = %d, p_ga_buf = %p \n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_aimember, m_i4GA_bufIndex,
        rAIInfo.p_ga_buf);
      return MTRUE;
    }

    if (aisa_thrd.run_status != 1) {
      rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_RUN;
      rAIInfo.p_ga_buf = m_AIGA_OutBuf[m_i4GA_bufIndex];
      m_i4GA_bufIndex = (m_i4GA_bufIndex + 1) % AIOUTPUT_BUF_NUM;
      aiga_thrd.run_status = 1;

      AI3A_LOG_IF(m_i4DgbLog,
        "[%s()][AI3A_STATE_READY][%d] MagicNum = %d, p_aimember = %p, "
        "m_i4GA_bufIndex = %d, p_ga_buf = %p \n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_aimember, m_i4GA_bufIndex,
        rAIInfo.p_ga_buf);

      ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
        ->postCmd(NULL, AI3A_THREAD_E2E, rAIInfo, m_rAWBStatInfo);
      aiga_thrd.dropframe = 0;
    } else {
      aiga_thrd.dropframe = aiga_thrd.dropframe + 1;
      aiga_thrd.skipframe = 0;

      AI3A_LOG_IF(m_i4DgbLog,
        "[%s()][AI3A_STATE_READY][%d] AIGA cannot run - "
        "MagicNum(%d) dropFrame(%d) \n",
        __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum,
        aiga_thrd.dropframe);
    }
  } else if ((aiga_thrd.state == AI3A_STATE_RUN) ||
             (aiga_thrd.state == AI3A_STATE_PROCESS)) {
    aiga_thrd.dropframe = aiga_thrd.dropframe + 1;
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][drop][%d] DropFrame = %d, MagicNum = %d, p_aimember = %p, "
      "m_i4GA_bufIndex = %d \n",
      __FUNCTION__, rAIInfo.i4SensorIdx,
      aiga_thrd.dropframe, rAIInfo.u4MagicNum, rAIInfo.p_aimember,
      m_i4GA_bufIndex);
  } else if (aiga_thrd.state == AI3A_STATE_INIT_FAIL) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][%d] MagicNum = %d, p_aimember = %p - init fail \n",
      __FUNCTION__, rAIInfo.i4SensorIdx,
      rAIInfo.u4MagicNum, rAIInfo.p_aimember);
  }

  return MTRUE;
}

MBOOL Ai3aMgr::setFSInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo) {
  MINT32 SrcSize = 0;
  m_rAIInfo_Runtime = rAIInfo;
  SrcSize = m_i4ai3ao_size_w * m_i4ai3ao_size_h * 2;
  aifs_thrd.run_status = 2;

  AI3A_LOG_IF(m_i4DgbLog,
    "[%s()][%d] MagicNum = %d, m_i4SkipFrame_FS = %d,m_i4MasterIdx = %d, "
    "AIFS_state = %d, SrcSize(%d), ImgSize(%d)\n",
    __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx, m_rAIInfo_Runtime.u4MagicNum,
    aifs_thrd.skipframe, m_rAIInfo_Runtime.i4MasterIdx, aifs_thrd.state,
    SrcSize, m_i4ai3ao_size_w * m_i4ai3ao_size_h * 2);

  // dump CRZO
  if (m_i4DumpCrzoEnable) {
    static MUINT32 count = 0;
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];
    MINT32 ret = 0;

    strncpy(folderName, "/data/vendor/camera_dump/crzo", FILE_NAME_SIZE);
    ret = snprintf(fileName, sizeof(fileName),
                   "/data/vendor/camera_dump/crzo/crzo_%d_%d.raw", count++,
                   m_rAIInfo_Runtime.u4MagicNum);
    if (ret >= 0) {
      if (dumpBuf(fileName, folderName, reinterpret_cast<void*>(yuvBuf),
                  SrcSize)) {
        AI3A_LOG_LV(AI3A_LOG_LV0, "[dump crzo] %s\n", fileName);
      }
    }
  }

  AI3AO_used(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

  if (aifs_thrd.state == AI3A_STATE_INIT_FAIL) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - AIFS init fail!\n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (aifs_thrd.state == AI3A_STATE_WAIT_UNINIT) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - AIFS wait uninit!\n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (aifs_thrd.state == AI3A_STATE_UNINIT) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - AIFS uninit!\n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  }

  if ((!aifs_thrd.enable) || aifs_thrd.adb_disable) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - AIFS disable\n", __FUNCTION__,
      m_rAIInfo_Runtime.i4SensorIdx, m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  }

  if (m_rAIInfo_Runtime.i4SensorIdx != m_rAIInfo_Runtime.i4MasterIdx) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - AIFS skip ! i4SensorIdx = %d,"
      " m_i4MasterIdx = %d \n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.i4MasterIdx);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (aifs_thrd.skipframe > 0) {
    aifs_thrd.skipframe--;
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) m_i4MasterIdx(%d) "
      "SkipFrame_FS = %d\n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum, m_rAIInfo_Runtime.i4MasterIdx,
      aifs_thrd.skipframe);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  } else if (m_rAIInfo_Runtime.u4MagicNum <= 0) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] crzo callback (magicNum %d) - no request\n", __FUNCTION__,
      m_rAIInfo_Runtime.i4SensorIdx, m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  }

  // calculte orientation
  if (!m_i4ManualOrientationEnable) {
    MINT32 orientation = 0;
    calculateRotateDegree(orientation);
    m_rAIInfo_Runtime.i4Orientation = orientation;
  } else {
    m_rAIInfo_Runtime.i4Orientation = m_i4ManualOrientation;
  }

  m_rAIInfo_Runtime.p_aifs_member = m_pAifsmember;
  m_yuvBuf = yuvBuf;
  m_rAIInfo_Runtime.support_fd_num = m_i4support_fd_num;
  m_rAIInfo_Runtime.support_fd_range = m_i4support_fd_range;

  {
    std::lock_guard<std::mutex> autoLock(m_AI3A_Mtx);
    m_rAIInfo = m_rAIInfo_Runtime;
  }

  if ((aifs_thrd.state == AI3A_STATE_READYTOINIT) ||
      (aifs_thrd.state == AI3A_STATE_INIT)) {
    m_rAIInfo_Runtime.eFsState = AI3A_STATE_INIT;

    AI3A_LOG_LV(AI3A_LOG_LV0,
     "[%s()][AI3A_STATE_INIT][%d] MagicNum(%d) m_pAifsmember(%p)"
     " orientation(%d) - crzo callback (magicNum %d)\n",
     __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
     m_rAIInfo_Runtime.u4MagicNum,
     m_rAIInfo_Runtime.p_aifs_member,
     m_rAIInfo_Runtime.i4Orientation, m_rAIInfo_Runtime.u4MagicNum);

    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

    m_rAIAWBInfo.fs_output.fs_enable = aifs_thrd.runtime_enable;
    m_rAIInfo_Runtime.i4FS_model = m_i4FS_model;
    m_rAIInfo_Runtime.fd_precheck_num = m_i4fd_precheck_num;
    for (int32_t i = 0; i < 3; i++) {
      m_rAIInfo_Runtime.fdwinMinSize[i] = m_i4fdwinMinSize[i];
    }
    for (int32_t idx = 0; idx < 6; idx++) {
      m_rAIInfo_Runtime.fdwinLeftPadding[idx] = m_i4fdwinLeftPadding[idx];
      m_rAIInfo_Runtime.fdwinRightPadding[idx] = m_i4fdwinRightPadding[idx];
      m_rAIInfo_Runtime.fdwinTopPadding[idx] = m_i4fdwinTopPadding[idx];
      m_rAIInfo_Runtime.fdwinBottomPadding[idx] = m_i4fdwinBottomPadding[idx];
    }

    aifs_thrd.run_status = 1;
    m_rAIInfo_Runtime.eFsState = aifs_thrd.state = AI3A_STATE_PROCESS;

    m_pThreadAI3A_FS = ThreadAI3A::createInstance(
        m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo_Runtime, m_rAWBStatInfo);
    ThreadAI3A::getInstance(m_pThreadAI3A_FS)
        ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo_Runtime, m_rAWBStatInfo);

    aifs_thrd.dropframe = 0;
  } else if (aifs_thrd.state == AI3A_STATE_READY) {
    // change fps when capture
    if (aifs_thrd.queue_len  != m_i4queueLen) {
      aifs_thrd.queue_len = m_i4queueLen;
      if (m_i4queueLen == 0) {
        // capture
        aifs_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aifs_thrd.cap_fps);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()][In capture - change fps] SkipFrame = %d  \n",
          __FUNCTION__, aifs_thrd.skipframe_ref);
      } else {
        aifs_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aifs_thrd.pv_fps);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()][In preview - change fps] SkipFrame = %d  \n",
          __FUNCTION__, aifs_thrd.skipframe_ref);
      }
    }

    AI3A_LOG_IF(m_i4DgbLog, "[%s()] QueueLen = %d, m_i4SkipFrame = %d",
                __FUNCTION__, m_i4queueLen, aifs_thrd.skipframe_ref);
    aifs_thrd.skipframe = aifs_thrd.skipframe_ref;

    // check if runtime disable or not
    if (!m_i4ManualAIAWB) {
      getAi3aRuntimeEnable(aifs_thrd, m_rAIInfo_Runtime);
    }
    m_rAIAWBInfo.fs_output.fs_enable = aifs_thrd.runtime_enable;

    if (aifs_thrd.runtime_enable == 0) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_READY][%d] Runtime disable - MagicNum(%d) "
        "p_Aifsparam(%p) - crzo callback (magicNum %d)\n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_aifs_member,
        m_rAIInfo_Runtime.u4MagicNum);
      m_rAIAWBInfo.fs_output.fs_output_valid = 0;
      AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);
      return MTRUE;
    }

    if (yuvBuf == NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_READY][%d] crzobuff is NULL - MagicNum(%d) "
        "p_aifs_member(%p) - crzo callback (magicNum %d)\n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_aifs_member,
        m_rAIInfo_Runtime.u4MagicNum);
      AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);
      return MTRUE;
    }

    if (m_rAIInfo_Runtime.p_aifs_member == NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_READY][%d] p_aifs_member is NULL - MagicNum(%d) "
        "p_aifs_member(%p) - crzo callback (magicNum %d)\n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_aifs_member,
        m_rAIInfo_Runtime.u4MagicNum);
      AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);

      return MTRUE;
    }

    m_rAIInfo_Runtime.eFsState = aifs_thrd.state = AI3A_STATE_RUN;
    memset(m_AIFS_OutBuf[m_i4FS_bufIndex], '\0', m_i4FS_bufSize);
    m_rAIInfo_Runtime.p_fs_buf = m_AIFS_OutBuf[m_i4FS_bufIndex];
    for (int32_t fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
      // R buf
      memset(m_AIFS_RBuf[m_i4FS_bufIndex][fd_cnt], '\0', m_i4FS_LabelbufSize);
      m_rAIInfo_Runtime.p_fs_r_buf[fd_cnt] =
        m_AIFS_RBuf[m_i4FS_bufIndex][fd_cnt];
      // G buf
      memset(m_AIFS_GBuf[m_i4FS_bufIndex][fd_cnt], '\0', m_i4FS_LabelbufSize);
      m_rAIInfo_Runtime.p_fs_g_buf[fd_cnt] =
        m_AIFS_GBuf[m_i4FS_bufIndex][fd_cnt];
      // B buf
      memset(m_AIFS_BBuf[m_i4FS_bufIndex][fd_cnt], '\0', m_i4FS_LabelbufSize);
      m_rAIInfo_Runtime.p_fs_b_buf[fd_cnt] =
        m_AIFS_BBuf[m_i4FS_bufIndex][fd_cnt];
      // Y buf
      memset(m_AIFS_YBuf[m_i4FS_bufIndex][fd_cnt], '\0', m_i4FS_LabelbufSize);
      m_rAIInfo_Runtime.p_fs_y_buf[fd_cnt] =
        m_AIFS_YBuf[m_i4FS_bufIndex][fd_cnt];
    }

    m_i4FS_bufIndex = (m_i4FS_bufIndex + 1) % AIOUTPUT_BUF_NUM;

    m_rAIInfo_Runtime.vpubuff_info.crzobuff = yuvBuf;
    m_rAIInfo_Runtime.vpubuff_info.pp_fd = vpubuff_info.pp_fd;
    m_rAIInfo_Runtime.vpubuff_info.ppbuff =
      (unsigned char*)vpubuff_info.ppbuff;
    m_rAIInfo_Runtime.vpubuff_info.ion_drv_handle =
      vpubuff_info.ion_drv_handle;
    aifs_thrd.run_status = 1;

    AI3A_LOG_IF(m_i4DgbLog,
                "[%s()][AI3A_STATE_READY] vpubuf info: crzo_df=%d, "
                "crzobuff=%p, pp_fd=%d, ppbuff=%p , handle=%d",
                __FUNCTION__, m_rAIInfo_Runtime.vpubuff_info.crzo_fd,
                m_rAIInfo_Runtime.vpubuff_info.crzobuff,
                m_rAIInfo_Runtime.vpubuff_info.pp_fd,
                m_rAIInfo_Runtime.vpubuff_info.ppbuff,
                m_rAIInfo_Runtime.vpubuff_info.ion_drv_handle);

    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][AI3A_STATE_READY][%d] MagicNum(%d) p_aifs_member(%p) "
      "m_i4FS_bufIndex(%d) p_fs_buf(%p)"
      " p_fs_r_buf[0]= %p, p_fs_g_buf[0]= %p, p_fs_b_buf[0]= %p,"
      " p_fs_y_buf[0]= %p, fd_en= %d\n",
      __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
      m_rAIInfo_Runtime.u4MagicNum,
      m_rAIInfo_Runtime.p_aifs_member, m_i4FS_bufIndex,
      m_rAIInfo_Runtime.p_fs_buf,
      m_rAIInfo_Runtime.p_fs_r_buf[0],
      m_rAIInfo_Runtime.p_fs_g_buf[0],
      m_rAIInfo_Runtime.p_fs_b_buf[0],
      m_rAIInfo_Runtime.p_fs_y_buf[0],
      m_rAIInfo_Runtime.fd_enable);

    ThreadAI3A::getInstance(m_pThreadAI3A_FS)
        ->postCmd(yuvBuf, AI3A_THREAD_FS, m_rAIInfo_Runtime, m_rAWBStatInfo);

    aifs_thrd.dropframe = 0;
  } else if ((aifs_thrd.state == AI3A_STATE_RUN) ||
             (aifs_thrd.state == AI3A_STATE_PROCESS)) {
    aifs_thrd.dropframe = aifs_thrd.dropframe + 1;
    AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][drop][%d] DropFrame(%d) MagicNum(%d) p_aifs_member(%p) "
        "orientation(%d) - crzo callback (magicNum %d)\n",
        __FUNCTION__, m_rAIInfo_Runtime.i4SensorIdx,
        aifs_thrd.dropframe, m_rAIInfo_Runtime.u4MagicNum,
        m_rAIInfo_Runtime.p_aifs_member, m_rAIInfo_Runtime.i4Orientation,
        m_rAIInfo_Runtime.u4MagicNum);
    AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);
  }

  return MTRUE;
}

MBOOL Ai3aMgr::setAIAWBInfo(AI3A_Thread rAI3A_thread,
                            AIAWB_INFO_T rAIAWBInfo,
                            AIInfo_T& rAIInfo,
                            void* p_ai) {
  MINT32 ret = 0;

  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      if (rAIAWBInfo.u4MagicNum_SA != 0) {
        AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);
        AI3A_LOG_IF(m_i4DgbLog,
          "[%s] crzo callback (magicNum %d)\n", __FUNCTION__,
          rAIAWBInfo.u4MagicNum_SA);
      }

      {
        std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);

        if (aisa_thrd.state == AI3A_STATE_WAIT_UNINIT) {
          m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_UNINIT;
          if (!aisa_thrd.adb_disable) {
            m_rAIInfo.p_param = m_pParam = p_ai;

            ThreadAI3A::getInstance(m_pThreadAI3A_Seg)
              ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo, m_rAWBStatInfo);
          }
        } else if (aisa_thrd.state != AI3A_STATE_INIT) {
          m_rAIAWBInfo.i4SensorDev = rAIAWBInfo.i4SensorDev;
          m_rAIAWBInfo.u4MagicNum_SA = rAIAWBInfo.u4MagicNum_SA;
          m_rAIAWBInfo.i4OutputValid = rAIAWBInfo.i4OutputValid;

          if (m_rAIAWBInfo.i4OutputValid == 1) {
            m_rAIAWBInfo.p_sa_buf = rAIAWBInfo.p_sa_buf;
            m_rAIAWBInfo.i4sa_bufsize = m_i4SA_bufSize;
            m_rAIAWBInfo.i4sa_dumpsize = m_i4SA_dumpSize;
            m_rAIAWBInfo.i4orientation = rAIAWBInfo.i4orientation;
            m_rAIAWBInfo.aao_magic_num = rAIAWBInfo.aao_magic_num;

            char* buf_ptr = reinterpret_cast<char*>(m_rAIAWBInfo.p_sa_buf) +
                            m_i4SA_bufSize;
            int32_t* dst_ptr = reinterpret_cast<int32_t*>(buf_ptr);
            *dst_ptr = m_rAIAWBInfo.u4MagicNum_SA;
            *(dst_ptr+1) = m_rAIAWBInfo.i4orientation;
          }
          m_rAIInfo.p_param = m_pParam = p_ai;
          aisa_thrd.state = AI3A_STATE_READY;
        }
      }

      // dump dbg output
      if (m_i4DumpdbgEnable) {
        static MUINT32 count = 0;
        char fileName[FILE_NAME_SIZE];
        char folderName[FILE_NAME_SIZE];
        MINT32 size;
        size = rAIInfo.i4_dbg_size;
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()] pdbg_out = %p, dump size = %d\n", __FUNCTION__,
          rAIInfo.p_dbg_out, size);
        strncpy(folderName, "/data/vendor/camera_dump/dbgout", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/dbgout/dbgout_%d_%d.raw", count++,
                 m_rAIAWBInfo.u4MagicNum_SA);
        if (ret > 0) {
          if (dumpBuf(fileName, folderName,
                    reinterpret_cast<void*>(rAIInfo.p_dbg_out), size)) {
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s()][dump dbg out] %s\n", __FUNCTION__, fileName);
          }
        }
      }

      // dump SA map
      if (m_i4DumpMapEnable) {
        static MUINT32 count = 0;
        char fileName[FILE_NAME_SIZE];
        char folderName[FILE_NAME_SIZE];
        MINT32 size;
        size = m_rAIAWBInfo.i4sa_dumpsize;
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()] dump size = %d\n", __FUNCTION__, size);
        strncpy(folderName, "/data/vendor/camera_dump/map", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/map/sa_map_%d_%d.raw", count++,
                 m_rAIAWBInfo.u4MagicNum_SA);
        if (ret > 0) {
          if (dumpAISA(fileName, folderName,
                     reinterpret_cast<void*>(m_rAIAWBInfo.p_sa_buf), size)) {
            AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s()][dump map] %s\n", __FUNCTION__, fileName);
          }
        }
      }

      // sump SA bin
      if (m_i4DumpAISAbinEnable) {
        // dump map for preview
        char fileName[FILE_NAME_SIZE];
        char folderName[FILE_NAME_SIZE];
        MINT32 size;
        size = m_rAIAWBInfo.i4sa_bufsize;
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()] dump size = %d\n", __FUNCTION__, size);
        strncpy(folderName, "/data/vendor/camera_dump/map", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/map/aisa_map.bin");
        if (ret > 0) {
          if (dumpAISA(fileName, folderName,
                     reinterpret_cast<void*>(m_rAIAWBInfo.p_sa_buf), size)) {
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[%s()][dump AISA bin] %s\n", __FUNCTION__, fileName);
          }
        }
      }

      break;
    case AI3A_THREAD_E2E:
      {
        std::lock_guard<std::mutex> autoLock(aiga_thrd.state_mtx);

        if (aiga_thrd.state == AI3A_STATE_WAIT_UNINIT) {
          m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_UNINIT;
          if (!aiga_thrd.adb_disable) {
            m_rAIInfo.p_aimember = m_pAimember = p_ai;

            ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
              ->postCmd(NULL, AI3A_THREAD_E2E, m_rAIInfo, m_rAWBStatInfo);
          }
        } else if (aiga_thrd.state != AI3A_STATE_INIT) {
          m_rAIAWBInfo.i4SensorDev = rAIAWBInfo.i4SensorDev;
          m_rAIAWBInfo.u4MagicNum_GA = rAIAWBInfo.u4MagicNum_GA;
          m_rAIAWBInfo.p_ga_buf = rAIAWBInfo.p_ga_buf;
          m_rAIAWBInfo.i4ga_bufsize = m_i4GA_bufSize;
          m_rAIInfo.p_aimember = m_pAimember = p_ai;
          aiga_thrd.state = AI3A_STATE_READY;
        }
      }

      // dump GA buf
      if (m_i4DumpGaOutEnable) {
        static MUINT32 count = 0;
        char fileName[FILE_NAME_SIZE];
        char folderName[FILE_NAME_SIZE];
        MINT32 size;
        size = m_rAIAWBInfo.i4ga_bufsize;
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s()] dump size = %d\n", __FUNCTION__, size);
        strncpy(folderName, "/data/vendor/camera_dump/ga", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
                       "/data/vendor/camera_dump/ga/ga_%d_%d.raw", count++,
                       m_rAIAWBInfo.u4MagicNum_GA);
        if (ret >= 0) {
          if (dumpBuf(fileName, folderName,
                      reinterpret_cast<void*>(m_rAIAWBInfo.p_ga_buf), size)) {
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[%s()][dump ga output] %s\n", __FUNCTION__, fileName);
          }
        }
      }

      break;
    case AI3A_THREAD_FS:
      if (rAIAWBInfo.fs_output.fs_req_id != 0) {
        AI3AO_release(AI3A_THREAD_FS, m_rAIInfo_Runtime.ai3ao_id);
        AI3A_LOG_IF(m_i4DgbLog,
          "[%s] crzo callback (magicNum %d)\n", __FUNCTION__,
          rAIAWBInfo.fs_output.fs_req_id);
      }

      {
        std::lock_guard<std::mutex> autoLock(aifs_thrd.state_mtx);

        if (aifs_thrd.state == AI3A_STATE_WAIT_UNINIT) {
          m_rAIInfo.eFsState = aifs_thrd.state = AI3A_STATE_UNINIT;
          if (!aifs_thrd.adb_disable) {
            m_rAIInfo.p_aifs_member = m_pAifsmember = p_ai;

            ThreadAI3A::getInstance(m_pThreadAI3A_FS)
              ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo, m_rAWBStatInfo);
          }
        } else if (aifs_thrd.state != AI3A_STATE_INIT) {
          m_rAIAWBInfo.i4SensorDev = rAIAWBInfo.i4SensorDev;

          if (rAIAWBInfo.fs_output.fs_output_valid == 1) {
            m_rAIAWBInfo.fs_output = rAIAWBInfo.fs_output;
            m_rAIAWBInfo.fs_output.fs_dumpsize = m_i4FS_dumpSize;
            aifs_thrd.update_result = 1;

          // NDD dump data
            int32_t offset = m_rAIAWBInfo.fs_output.fs_labelsize*4 +
              DUMPINFO_FD_INFO;  // r/g/b/y
            int32_t labelsize = m_rAIAWBInfo.fs_output.fs_labelsize;

            char* buf_ptr = reinterpret_cast<char*>
            (m_rAIAWBInfo.fs_output.fs_buf) + m_rAIAWBInfo.fs_output.fs_bufsize;

            AI3A_LOG_IF(m_i4DgbLog,
            "[%s] fs_bufsize(%d) dumpSize(%d) offset(%d)\n", __FUNCTION__,
            m_rAIAWBInfo.fs_output.fs_bufsize,
            m_rAIAWBInfo.fs_output.fs_dumpsize, offset);

            int32_t* dst_ptr = reinterpret_cast<int32_t*>(buf_ptr);
            // magic num
            *dst_ptr = m_rAIAWBInfo.fs_output.fs_req_id;
            // orientation
            *(dst_ptr+1) = m_rAIAWBInfo.fs_output.orientation;
            // Revision = 0
            *(dst_ptr+2) = 0;
            // map size = 128x96x2
            *(dst_ptr+3) = m_rAIInfo.i4windownum_x * m_rAIInfo.i4windownum_y *
                           2;
            // Max FS support (3)
            *(dst_ptr+4) = AIFA_MAX_FD_SUPPORT;
            // Label size (5)
            *(dst_ptr+5) = labelsize;
            // Total FS count detected (0~3)
            *(dst_ptr+6) = m_rAIAWBInfo.fs_output.fs_count;

            // FD info
            for (int32_t i = 0; i < AIFA_MAX_FD_SUPPORT; i++) {
              // enable
              *(dst_ptr+7+i*offset) = m_rAIAWBInfo.fs_output.fs_fd_enable[i];
              // FD index
              *(dst_ptr+8+i*offset) = m_rAIAWBInfo.fs_output.fd_idx[i];
              // fs_area start x
              *(dst_ptr+9+i*offset) = m_rAIAWBInfo.fs_output.fs_crop_x[i];
              // fs_area start y
              *(dst_ptr+10+i*offset) = m_rAIAWBInfo.fs_output.fs_crop_y[i];
              // fs_area end x
              *(dst_ptr+11+i*offset) = m_rAIAWBInfo.fs_output.fs_crop_x_end[i];
              // fs_area end y
              *(dst_ptr+12+i*offset) = m_rAIAWBInfo.fs_output.fs_crop_y_end[i];

              for (int32_t idx_r = 0; idx_r < labelsize; idx_r++) {
                int32_t* fs_label_r_ptr = reinterpret_cast<int32_t*>
                       (m_rAIAWBInfo.fs_output.fs_r_buf[i]);
                // fs_label_r 0~n
                *(dst_ptr+13+offset*i+idx_r) = *(fs_label_r_ptr + idx_r);
              }

              for (int32_t idx_g = 0; idx_g < labelsize; idx_g++) {
                int32_t* fs_label_g_ptr = reinterpret_cast<int32_t*>
                         (m_rAIAWBInfo.fs_output.fs_g_buf[i]);
                // fs_label_g 0~n
                *(dst_ptr+13+offset*i+labelsize+idx_g) =
                  *(fs_label_g_ptr + idx_g);
              }

              for (int32_t idx_b = 0; idx_b < labelsize; idx_b++) {
                int32_t* fs_label_b_ptr = reinterpret_cast<int32_t*>
                         (m_rAIAWBInfo.fs_output.fs_b_buf[i]);
                // fs_label_b 0~n
                *(dst_ptr+13+offset*i+labelsize*2+idx_b) =
                  *(fs_label_b_ptr + idx_b);
              }

              for (int32_t idx_y = 0; idx_y < labelsize; idx_y++) {
                int32_t* fs_label_y_ptr = reinterpret_cast<int32_t*>
                         (m_rAIAWBInfo.fs_output.fs_y_buf[i]);
                // fs_label_y 0~n
                *(dst_ptr+13+offset*i+labelsize*3+idx_y) =
                  *(fs_label_y_ptr + idx_y);
              }
            }
          }

          // dump preview FA output
          if (m_i4DumpFaOutEnable > 0) {
            static MUINT32 count = 0;
            char fileName[FILE_NAME_SIZE];
            char folderName[FILE_NAME_SIZE];
            MINT32 size;
            size = m_rAIAWBInfo.fs_output.fs_dumpsize;
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[%s()] dump size = %d\n", __FUNCTION__, size);
            strncpy(folderName, "/data/vendor/camera_dump/fa", FILE_NAME_SIZE);
            ret = snprintf(fileName, sizeof(fileName),
              "/data/vendor/camera_dump/fa/fa_%d_%d.raw", count++,
              m_rAIAWBInfo.fs_output.fs_req_id);
            if (ret >= 0) {
              if (dumpBuf(fileName, folderName,
                reinterpret_cast<void*>(m_rAIAWBInfo.fs_output.fs_buf),
                size)) {
                  AI3A_LOG_LV(AI3A_LOG_LV0,
                  "[%s()][dump fa output] %s\n", __FUNCTION__, fileName);
              }
            }
          }
        }
        m_rAIInfo.p_aifs_member = m_pAifsmember = p_ai;
        aifs_thrd.state = AI3A_STATE_READY;
      }
      break;
    default:
      break;
  }

  AI3A_LOG_IF(m_i4DgbLog,
      "[%s()][SA] MagicNum_SA(%d) AISA_state(%d) p_sa_buf(%p) ori(%d)"
      "[GA] MagicNum_GA(%d) AIGA_state(%d) p_ga_buf(%p)"
      "[FS] MagicNum_FS(%d) AIFS_state(%d) buf(%p) ori(%d)"
      "buf[0] r/g/b/y(%p/%p/%p/%p) aao_magic_num(%d) "
      "genderNum(%d) poseNum(%d) landmarkNum(%d)\n",
      __FUNCTION__,
      m_rAIAWBInfo.u4MagicNum_SA, aisa_thrd.state, m_rAIAWBInfo.p_sa_buf,
      m_rAIAWBInfo.i4orientation,
      m_rAIAWBInfo.u4MagicNum_GA, aiga_thrd.state, m_rAIAWBInfo.p_ga_buf,
      m_rAIAWBInfo.fs_output.fs_req_id, aifs_thrd.state,
      m_rAIAWBInfo.fs_output.fs_buf,  m_rAIAWBInfo.fs_output.orientation,
      m_rAIAWBInfo.fs_output.fs_r_buf[0],
      m_rAIAWBInfo.fs_output.fs_g_buf[0],
      m_rAIAWBInfo.fs_output.fs_b_buf[0],
      m_rAIAWBInfo.fs_output.fs_y_buf[0],
      m_rAIAWBInfo.fs_output.aao_magic_num,
      m_rAIAWBInfo.fs_output.genderNum,
      m_rAIAWBInfo.fs_output.poseNum,
      m_rAIAWBInfo.fs_output.landmarkNum);

  return MTRUE;
}

MBOOL Ai3aMgr::doErrorHandling(AI3A_Thread rAI3A_thread,
                               AIAWB_INFO_T rAIAWBInfo,
                               AIInfo_T& rAIInfo,
                               void* p_ai) {
  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      {
        std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);
        aisa_thrd.state = AI3A_STATE_INIT_FAIL;
        sem_post(&aisa_thrd.sem_stop);
      }
      break;
    case AI3A_THREAD_E2E:
      {
        std::lock_guard<std::mutex> autoLock(aiga_thrd.state_mtx);
        aiga_thrd.state = AI3A_STATE_INIT_FAIL;
        sem_post(&aiga_thrd.sem_stop);
      }
      break;
    case AI3A_THREAD_FS:
      {
        std::lock_guard<std::mutex> autoLock(aifs_thrd.state_mtx);
        aifs_thrd.state = AI3A_STATE_INIT_FAIL;
        sem_post(&aifs_thrd.sem_stop);
      }
      break;
    default:
      break;
  }
  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s()] rAI3A_thread(%d) state sa/ga/fa(%d/%d/%d)\n",
    __FUNCTION__, rAI3A_thread,
    aisa_thrd.state, aiga_thrd.state, aifs_thrd.state);
  return MTRUE;
}

MBOOL Ai3aMgr::getP1GGMSetting(P1GGM_SETTING_T& GGMsetting) {
  GGMsetting = m_rP1GGMsetting;

  AI3A_LOG_IF(m_i4DgbLog, "[%s()] GGMtable[64]=%d , GGMtable[128]=%d \n",
              __FUNCTION__, GGMsetting.i4GGMtable[64],
              GGMsetting.i4GGMtable[128]);

  return MTRUE;
}

MBOOL Ai3aMgr::getAIAWBDumpInfo(MINT32 magicNum, AIAWB_DUMP_T& rAIAWBDumpInfo) {
  rAIAWBDumpInfo.i4sa_bufsize = m_rAIAWBInfo.i4sa_bufsize;
  rAIAWBDumpInfo.p_sa_buf = m_rAIAWBInfo.p_sa_buf;
  rAIAWBDumpInfo.u4MagicNum_SA = m_rAIAWBInfo.u4MagicNum_SA;
  rAIAWBDumpInfo.i4orientation = m_rAIAWBInfo.i4orientation;

  // rAIAWBDumpInfo.rCRZCfg.crop_rect = m_rAIAWBInfo.rCRZCfg.crop_rect;
  // rAIAWBDumpInfo.rCRZCfg.dst_size = m_rAIAWBInfo.rCRZCfg.dst_size;
  // rAIAWBDumpInfo.rCRZCfg.img_size = m_rAIAWBInfo.rCRZCfg.img_size;

  // rAIAWBDumpInfo.rRRZCfg.crop_rect = m_rAIAWBInfo.rRRZCfg.crop_rect;
  // rAIAWBDumpInfo.rRRZCfg.dst_size = m_rAIAWBInfo.rRRZCfg.dst_size;

  rAIAWBDumpInfo.i4ga_bufsize = m_rAIAWBInfo.i4ga_bufsize;
  rAIAWBDumpInfo.p_ga_buf = m_rAIAWBInfo.p_ga_buf;

  AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] magicnum = %d, i4sa_bufsize(%d) p_sa_buf(%p) "
      "i4ga_bufsize(%d) p_ga_buf(%p) orientation(%d)",
      __FUNCTION__, magicNum, rAIAWBDumpInfo.i4sa_bufsize,
      rAIAWBDumpInfo.p_sa_buf, rAIAWBDumpInfo.i4ga_bufsize,
      rAIAWBDumpInfo.p_ga_buf, rAIAWBDumpInfo.i4orientation);

  return MTRUE;
}

MBOOL Ai3aMgr::setMaxFPS(MINT32 i4MaxFPS) {
  if (m_i4MaxFPS != i4MaxFPS) {
    m_i4MaxFPS = i4MaxFPS;
    m_u4ExposureTime = 1;
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] m_i4MaxFPS(%d) \n", __FUNCTION__, m_i4MaxFPS);
  }

  return MTRUE;
}

MBOOL Ai3aMgr::setExposureTime(MUINT32 u4ExposureTime) {
  if ((u4ExposureTime != 0) && (m_u4ExposureTime != u4ExposureTime)) {
    m_u4ExposureTime = u4ExposureTime;
    m_i4RealFPS = 1000000000 / m_u4ExposureTime;

    if (m_i4RealFPS >= m_i4MaxFPS)
      m_i4RealFPS = m_i4MaxFPS;

    aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aisa_thrd.pv_fps);
    aiga_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aiga_thrd.pv_fps);
    aifs_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aifs_thrd.pv_fps);

    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] m_i4MaxFPS(%d) m_i4RealFPS(%d) m_i4SkipFrame_ref"
      " SA/GA/FS(%d/%d/%d)\n", __FUNCTION__, m_i4MaxFPS, m_i4RealFPS,
      aisa_thrd.skipframe_ref, aiga_thrd.skipframe_ref,
      aifs_thrd.skipframe_ref);
  }
  return MTRUE;
}

MBOOL Ai3aMgr::getAi3aRuntimeEnable(AITHREAD_CTRL_T& rAIthrd_ctrl,
                                    AIInfo_T rAIInfo) {
  if (rAIInfo.u4ISO >= rAIthrd_ctrl.runtime_iso_thr) {
    if (rAIthrd_ctrl.runtime_enable == 1) {
      rAIthrd_ctrl.runtime_count++;
      if (rAIthrd_ctrl.runtime_count > rAIthrd_ctrl.runtime_cnt_thr) {
        rAIthrd_ctrl.runtime_enable = 0;
        rAIthrd_ctrl.runtime_count = 0;
        AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()] enable->disable\n", __FUNCTION__);
      }
    } else {
      rAIthrd_ctrl.runtime_count = 0;
    }
  } else {
    if (rAIthrd_ctrl.runtime_enable == 0) {
      rAIthrd_ctrl.runtime_count++;
      if (rAIthrd_ctrl.runtime_count > rAIthrd_ctrl.runtime_cnt_thr) {
        rAIthrd_ctrl.runtime_enable = 1;
        rAIthrd_ctrl.runtime_count = 0;
        AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()] disable->enable\n", __FUNCTION__);
      }
    } else {
      rAIthrd_ctrl.runtime_count = 0;
    }
  }
  AI3A_LOG_IF(
    m_i4DgbLog,
    "[%s()][Runtime] ISO(%d) ISOThr(%d) countThr(%d) count(%d) enable(%d)\n",
    __FUNCTION__, rAIInfo.u4ISO, rAIthrd_ctrl.runtime_iso_thr,
    rAIthrd_ctrl.runtime_cnt_thr, rAIthrd_ctrl.runtime_count,
    rAIthrd_ctrl.runtime_enable);

  return MTRUE;
}

MBOOL Ai3aMgr::setAETargetMode(eAETargetMODE mode) {
  if (m_eAETargetMode != mode) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] change AEtarget mode : %d -> %d\n", __FUNCTION__,
             m_eAETargetMode, mode);
    m_eAETargetMode = mode;
  }
  return MTRUE;
}

MBOOL Ai3aMgr::calculateRotateDegree(MINT32& Rot) {
  NSCam::Utils::SensorData acceDa;
  MBOOL acceDaVd = mpSensorProvider->getLatestSensorData(
    NSCam::Utils::SENSOR_TYPE_ACCELERATION, acceDa);

  if (acceDaVd && acceDa.timestamp) {
    float X, Y, Z;
    float OneEightyOverPi = 57.29577957855f;
    float magnitude;
    float angle;

    X = -(acceDa.acceleration[0]);
    Y = -(acceDa.acceleration[1]);
    Z = -(acceDa.acceleration[2]);
    magnitude = X * X + Y * Y;

    AI3A_LOG_IF(m_i4DgbLog, "[%s()] Acc(%f,%f,%f,%" PRId64 ")", __FUNCTION__,
      acceDa.acceleration[0], acceDa.acceleration[1], acceDa.acceleration[2],
      acceDa.timestamp);

    if (magnitude * 4 >= Z * Z) {
      angle = atan2(-Y, X) * OneEightyOverPi;
      m_i4Ori = 180 - round(angle);

      while (m_i4Ori >= 360) {
        m_i4Ori -= 360;
      }
      while (m_i4Ori < 0) {
        m_i4Ori += 360;
      }
      // AI3A_LOG_IF(m_i4DgbLog,"[%s()] angle(%d)", __FUNCTION__, angle);
      if (m_i4Ori >= 45 && m_i4Ori < 135) {
        m_i4Ori = 90;
      } else if (m_i4Ori >= 135 && m_i4Ori < 225) {
        m_i4Ori = 180;
      } else if (m_i4Ori >= 225 && m_i4Ori < 315) {
        m_i4Ori = 270;
      } else {
        m_i4Ori = 0;
      }

      if (m_i4SensorFacing == MTK_LENS_FACING_BACK) {
        Rot = m_i4Ori + m_i4SensorRot;  // Rot : raw orientation
      } else if (m_i4SensorFacing == MTK_LENS_FACING_FRONT) {
        Rot = (360 - m_i4Ori) + m_i4SensorRot;  // Rot : raw orientation
      }

      while (Rot >= 360) {
        Rot -= 360;
      }
      while (Rot < 0) {
        Rot += 360;
      }

      AI3A_LOG_IF(m_i4DgbLog, "[%s()] Rot(%d) m_i4Ori(%d) "
        "m_i4SensorRot(%d) m_i4SensorFacing(%d)", __FUNCTION__,
        Rot, m_i4Ori, m_i4SensorRot, m_i4SensorFacing);

      return MTRUE;
    } else {
      Rot = m_i4Ori + m_i4SensorRot;
      while (Rot >= 360) {
        Rot -= 360;
      }
      while (Rot < 0) {
        Rot += 360;
      }
      AI3A_LOG_IF(m_i4DgbLog,
        "[%s()] keep previous orientation : Rot(%d), "
        "m_i4Ori(%d), m_i4SensorRot(%d)",
        __FUNCTION__, Rot, m_i4Ori, m_i4SensorRot);
      return MTRUE;
      // MY_LOGW("magnitude too small, cannot trust");
    }
  }
  return MFALSE;
}

MBOOL Ai3aMgr::setOriInfo(Ori_T& rOri) {
  // Get sensor orientation
  m_i4SensorRot = rOri.i4SensorOrientation;
  m_i4SensorFacing = rOri.i4Facing;
  if (m_i4SensorFacing == MTK_LENS_FACING_BACK) {
    m_i4SensorRot = m_i4SensorRot - 90;
  } else if (m_i4SensorFacing == MTK_LENS_FACING_FRONT) {
    m_i4SensorRot = m_i4SensorRot - 270;
  } else {
    m_i4SensorRot = 0;
  }

  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s()] m_i4SensorFacing = %d, m_i4SensorRot = %d \n", __FUNCTION__,
    m_i4SensorFacing, m_i4SensorRot);

  return MTRUE;
}

MBOOL Ai3aMgr::initBuf(AI3A_Thread rAI3A_thread, AIInfo_T& rAIInfo) {
  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      m_i4SA_dumpSize = rAIInfo.i4_sa_bufSize +
        (sizeof(int32_t) * (DUMPINFO_AISA + DUMPINFO_SIZE));

      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
        m_AISA_OutBuf[i] = (unsigned char*)malloc(m_i4SA_dumpSize);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s] m_AISA_OutBuf[%d]: %p size(%d)", __FUNCTION__, i,
          m_AISA_OutBuf[i], m_i4SA_dumpSize);
      }
      rAIInfo.p_sa_buf = m_AISA_OutBuf[m_i4SA_bufIndex];
      m_i4SA_bufIndex = (m_i4SA_bufIndex + 1) % AIOUTPUT_BUF_NUM;
      m_i4SA_bufSize = rAIInfo.i4_sa_bufSize;

      m_rAIInfo.p_param = m_pParam = rAIInfo.p_param;

      AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s][SA] sa_buf(%p) SA_bufIndex(%d) AISA_state(%d)"
          " m_pParam(%p)",
          __FUNCTION__, rAIInfo.p_sa_buf, m_i4SA_bufIndex, aisa_thrd.state,
          m_pParam);

      break;

    case AI3A_THREAD_E2E:
      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
        m_AIGA_OutBuf[i] = (unsigned char*)malloc(rAIInfo.i4_ga_bufSize);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s] m_AIGA_OutBuf[%d]: %p", __FUNCTION__, i,
          m_AIGA_OutBuf[i]);
      }
      rAIInfo.p_ga_buf = m_AIGA_OutBuf[m_i4GA_bufIndex];
      m_i4GA_bufIndex = (m_i4GA_bufIndex + 1) % AIOUTPUT_BUF_NUM;
      m_i4GA_bufSize = rAIInfo.i4_ga_bufSize;

      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s] rAIInfo.p_ga_buf= %p , m_i4GA_bufIndex= %d",
        __FUNCTION__, rAIInfo.p_ga_buf, m_i4GA_bufIndex);
      break;

    case AI3A_THREAD_FS:
      m_i4FS_bufSize = rAIInfo.i4_fs_bufSize;
      m_i4FS_LabelbufSize = rAIInfo.i4_fs_labelSize;
      m_i4FS_dumpSize = m_i4FS_bufSize + (sizeof(int32_t) *
        (DUMPINFO_AIFA + AIFA_MAX_FD_SUPPORT*
          (DUMPINFO_FD_INFO + m_i4FS_LabelbufSize*4)));

      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
        m_AIFS_OutBuf[i] = (unsigned char*)malloc(m_i4FS_dumpSize);
          AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s] m_AIFS_OutBuf[%d]: %p dumpsize(%d)", __FUNCTION__, i,
          m_AIFS_OutBuf[i], m_i4FS_dumpSize);

        for (MINT32 fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
          m_AIFS_RBuf[i][fd_cnt] = reinterpret_cast<int32_t *>
            (malloc(sizeof(int32_t) * m_i4FS_LabelbufSize));
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s] m_AIFS_RBuf[%d][%d]: %p size(%d)", __FUNCTION__, i, fd_cnt,
            m_AIFS_RBuf[i][fd_cnt], m_i4FS_LabelbufSize);

          m_AIFS_GBuf[i][fd_cnt] = reinterpret_cast<int32_t *>
            (malloc(sizeof(int32_t) * m_i4FS_LabelbufSize));
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s] m_AIFS_GBuf[%d][%d]: %p size(%d)", __FUNCTION__, i, fd_cnt,
            m_AIFS_GBuf[i][fd_cnt], m_i4FS_LabelbufSize);

          m_AIFS_BBuf[i][fd_cnt] = reinterpret_cast<int32_t *>
            (malloc(sizeof(int32_t) * m_i4FS_LabelbufSize));
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s] m_AIFS_BBuf[%d][%d]: %p size(%d)", __FUNCTION__, i, fd_cnt,
            m_AIFS_BBuf[i][fd_cnt], m_i4FS_LabelbufSize);

          m_AIFS_YBuf[i][fd_cnt] = reinterpret_cast<int32_t *>
            (malloc(sizeof(int32_t) * m_i4FS_LabelbufSize));
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s] m_AIFS_YBuf[%d][%d]: %p size(%d)", __FUNCTION__, i, fd_cnt,
            m_AIFS_YBuf[i][fd_cnt], m_i4FS_LabelbufSize);
        }
      }
      rAIInfo.p_fs_buf = m_AIFS_OutBuf[m_i4FS_bufIndex];

      for (MINT32 fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
        rAIInfo.p_fs_r_buf[fd_cnt] = m_AIFS_RBuf[m_i4FS_bufIndex][fd_cnt];
        rAIInfo.p_fs_g_buf[fd_cnt] = m_AIFS_GBuf[m_i4FS_bufIndex][fd_cnt];
        rAIInfo.p_fs_b_buf[fd_cnt] = m_AIFS_BBuf[m_i4FS_bufIndex][fd_cnt];
        rAIInfo.p_fs_y_buf[fd_cnt] = m_AIFS_YBuf[m_i4FS_bufIndex][fd_cnt];
      }

      m_i4FS_bufIndex = (m_i4FS_bufIndex + 1) % AIOUTPUT_BUF_NUM;
      m_i4FS_bufSize = rAIInfo.i4_fs_bufSize;
      m_i4FS_LabelbufSize = rAIInfo.i4_fs_labelSize;
      m_rAIInfo.p_aifs_member = m_pAifsmember = rAIInfo.p_aifs_member;

      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][FS] fs_buf(%p) FS_bufIndex(%d) aifs_member(%p) ",
        __FUNCTION__, rAIInfo.p_fs_buf, m_i4FS_bufIndex, m_pAifsmember);
    break;
  }

  return MTRUE;
}

MBOOL Ai3aMgr::uninitBuf(AI3A_Thread rAI3A_thread) {
  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
        free(m_AISA_OutBuf[i]);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s] m_AISA_OutBuf[%d]: %p -> NULL", __FUNCTION__, i,
          m_AISA_OutBuf[i]);
        m_AISA_OutBuf[i] = NULL;
      }

      m_rAIInfo.p_param = m_pParam = NULL;
      aisa_thrd.state = m_rAIInfo.eSaState = AI3A_STATE_READYTOINIT;

      sem_post(&aisa_thrd.sem_stop);
      AI3A_LOG("[%s()][AISA]wait ++\n", __FUNCTION__);
      // "[%s()][AISA]wait ++: sem_stop(%d)\n", __FUNCTION__,
      // aisa_thrd.sem_stop);
      break;

    case AI3A_THREAD_E2E:
      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
        free(m_AIGA_OutBuf[i]);
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%s] m_AIGA_OutBuf[%d]: %p -> NULL", __FUNCTION__, i,
          m_AIGA_OutBuf[i]);
        m_AIGA_OutBuf[i] = NULL;
      }

      m_rAIInfo.p_aimember = m_pAimember = NULL;
      aiga_thrd.state = m_rAIInfo.eGaState = AI3A_STATE_READYTOINIT;

      sem_post(&aiga_thrd.sem_stop);
      AI3A_LOG("[%s()][AIGA]wait ++\n", __FUNCTION__);
      // "[%s()][AIGA]wait ++: sem_aiga_stop(%d)\n", __FUNCTION__,
      // aiga_thrd.sem_stop);
      break;

    case AI3A_THREAD_FS:
      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
          if (m_AIFS_OutBuf[i] != NULL)
            free(m_AIFS_OutBuf[i]);
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s] m_AIFS_OutBuf[%d]: %p -> NULL", __FUNCTION__, i,
            m_AIFS_OutBuf[i]);
          m_AIFS_OutBuf[i] = NULL;

          for (MINT32 fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
            if (m_AIFS_RBuf[i][fd_cnt] != NULL)
              free(m_AIFS_RBuf[i][fd_cnt]);
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[%s] m_AIFS_RBuf[%d][%d]: %p -> NULL", __FUNCTION__, i, fd_cnt,
              m_AIFS_RBuf[i][fd_cnt]);
            m_AIFS_RBuf[i][fd_cnt] = NULL;

            if (m_AIFS_GBuf[i][fd_cnt] != NULL)
              free(m_AIFS_GBuf[i][fd_cnt]);
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[%s] m_AIFS_GBuf[%d][%d]: %p -> NULL", __FUNCTION__, i, fd_cnt,
              m_AIFS_GBuf[i][fd_cnt]);
            m_AIFS_GBuf[i][fd_cnt] = NULL;

            if (m_AIFS_BBuf[i][fd_cnt] != NULL)
              free(m_AIFS_BBuf[i][fd_cnt]);
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[%s] m_AIFS_BBuf[%d][%d]: %p -> NULL", __FUNCTION__, i, fd_cnt,
              m_AIFS_BBuf[i][fd_cnt]);
            m_AIFS_BBuf[i][fd_cnt] = NULL;

            if (m_AIFS_YBuf[i][fd_cnt] != NULL)
              free(m_AIFS_YBuf[i][fd_cnt]);
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[%s] m_AIFS_YBuf[%d][%d]: %p -> NULL", __FUNCTION__, i, fd_cnt,
              m_AIFS_YBuf[i][fd_cnt]);
            m_AIFS_YBuf[i][fd_cnt] = NULL;
          }
        }

        m_rAIInfo.p_aifs_member = m_pAifsmember = NULL;
        aifs_thrd.state = m_rAIInfo.eFsState = AI3A_STATE_READYTOINIT;

        sem_post(&aifs_thrd.sem_stop);
        AI3A_LOG("[%s()][AIFS]wait ++\n", __FUNCTION__);
        // "[%s()][AIFS]wait ++: sem_stop(%d)\n", __FUNCTION__,
        // aifs_thrd.sem_stop);
        break;
  }
  return MTRUE;
}

MBOOL Ai3aMgr::preprocess(const aao_raw_data* aaoBuf) {
  eAIGA_RETURN_CODE ret;
  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s] aao(%p) m_pAimember(%p)\n", __FUNCTION__, aaoBuf, m_pAimember);

  if ((m_pAimember != NULL) && (aiga_thrd.state == AI3A_STATE_READY)
      && (aiga_thrd.skipframe == 0)) {
      ret = aiga_hls_preprocess(const_cast<aao_raw_data*>(aaoBuf), m_pAimember);
      if (ret != eAIGA_RETURN_SUCCESS)
        AI3A_LOG_IF(m_i4DgbLog, "[%s][%d] aiga_hls_preprocess ret: %d",
        __FUNCTION__, m_i4sensor_idx, ret);
  } else {
      AI3A_LOG_IF(m_i4DgbLog, "[%s][%d] skip preprocess\n",
       __FUNCTION__, m_i4sensor_idx);
  }

  return MTRUE;
}

MBOOL Ai3aMgr::AI3AO_release(AI3A_Thread rAI3A_thread, uint64_t ai3ao_id) {
  int32_t need_release = 0;
  AAA_TRACE_D("AI3AO_release");
  std::lock_guard<std::mutex> autoLock(m_AI3AO_Mtx);

  std::vector<uint64_t>::iterator it_sa = std::find(aisa_ai3ao_id.begin(),
    aisa_ai3ao_id.end(), ai3ao_id);
  std::vector<uint64_t>::iterator it_fa = std::find(aifa_ai3ao_id.begin(),
    aifa_ai3ao_id.end(), ai3ao_id);

  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      if (it_sa != aisa_ai3ao_id.end()) {  // found ai3ao id
        aisa_ai3ao_id.erase(it_sa);
        if (it_fa == aifa_ai3ao_id.end()) {
          need_release = 1;
        }
        AI3A_LOG_IF(m_i4DgbLog,
          "[%s] ai3ao found in aisa: id(%#lx) need_release(%d) \n",
          __FUNCTION__, ai3ao_id, need_release);
      } else {
        AI3A_LOG_IF(m_i4DgbLog,
          "[%s] ai3ao not found in aisa: id(%#lx) \n", __FUNCTION__, ai3ao_id);
      }

    break;
    case AI3A_THREAD_FS:
      if (it_fa != aifa_ai3ao_id.end()) {  // found ai3ao id
        aifa_ai3ao_id.erase(it_fa);
        if (it_sa == aisa_ai3ao_id.end()) {
          need_release = 1;
        }
        AI3A_LOG_IF(m_i4DgbLog,
          "[%s] ai3ao found in aifa: id(%#lx) need_release(%d) \n",
          __FUNCTION__, ai3ao_id, need_release);
      } else {
        AI3A_LOG_IF(m_i4DgbLog,
          "[%s] ai3ao not found in aifa: id(%#lx) \n", __FUNCTION__, ai3ao_id);
      }
    break;
  }

  if (need_release == 1) {
    ai3ao_release_id.push_back(ai3ao_id);
    AI3A_LOG_IF(m_i4DgbLog, "[%s] ai3ao id (%#lx)\n", __FUNCTION__, ai3ao_id);
  }
  AAA_TRACE_END_D;
  return MTRUE;
}

MBOOL  Ai3aMgr::AI3AO_used(AI3A_Thread rAI3A_thread, uint64_t ai3ao_id) {
  AAA_TRACE_D("AI3AO_used");
  std::lock_guard<std::mutex> autoLock(m_AI3AO_Mtx);
  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      aisa_ai3ao_id.push_back(ai3ao_id);
      AI3A_LOG_IF(m_i4DgbLog, "[%s()][AISA] use ai3ao id(%#lx)\n",
        __FUNCTION__, ai3ao_id);
    break;
    case AI3A_THREAD_FS:
      aifa_ai3ao_id.push_back(ai3ao_id);
      AI3A_LOG_IF(m_i4DgbLog, "[%s()][AIFA] use ai3ao id(%#lx)\n",
        __FUNCTION__, ai3ao_id);
    break;
  }

  std::vector<uint64_t>::iterator it_ai3ao =
    std::find(ai3ao_release_id.begin(), ai3ao_release_id.end(), ai3ao_id);

  if (it_ai3ao != ai3ao_release_id.end()) {  // found ai3ao id
    ai3ao_release_id.erase(it_ai3ao);
  }
  AAA_TRACE_END_D;
  return MTRUE;
}

MBOOL Ai3aMgr::setFDInfo(MVOID* a_sFaces,
                MINT32 i4tgwidth, MINT32 i4tgheight) {
  MtkCameraFaceMetadata* pFaces =
      reinterpret_cast<MtkCameraFaceMetadata*>(a_sFaces);

  MUINT32 ifaceIdx = 0;
  // m_bIsFD = MTRUE;

  if (pFaces == NULL) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] FD window is NULL pointer 1\n", __FUNCTION__);
    return MTRUE;
  }
/*
    // First time with face to without face
    if (fd_area.count && (pFaces->number_of_faces == 0)) {
      m_bFaceAWBAreaChage = MTRUE;
      AI3AIMP_LOG("[%s()] First frame without face Count %d ->%d \n", __FUNCTION__,
              fd_area.count, pFaces->number_of_faces);
    }
*/
    // Clear m_eAWBFDArea content
    memset(&fd_area, 0, sizeof(fd_area));
    m_genderNum = 0;
    m_poseNum = 0;
    m_landmarkNum = 0;

    int32_t face_max = std::min(MAX_AI3A_FD_COUNT, AI3A_MAX_FD_METER_AREAS);

    if (m_fd_enable == MTRUE) {
      // Define FD area number
      if (pFaces->number_of_faces > face_max) {
        m_fd_area_cnt = face_max;
      } else {
        m_fd_area_cnt = pFaces->number_of_faces;
      }
      // portrait
      /*
      fd_area.port_info.enable = pFaces->CNNFaces.PortEnable;
      fd_area.port_info.f_is_portrait = pFaces->CNNFaces.CnnResult1;
      fd_area.port_info.f_no_portrait = pFaces->CNNFaces.CnnResult0;
      fd_area.port_info.is_portrait = pFaces->CNNFaces.IsTrueFace;
      fd_area.ml_gender_dbg_info = pFaces->fld_GenderInfo[0];
      */
      m_genderNum = pFaces->genderNum;
      m_poseNum = pFaces->poseNum;
      m_landmarkNum = pFaces->landmarkNum;

      AI3A_LOG_IF(m_i4DgbLog,
        "[%s()] fd_count : %d\n", __FUNCTION__, m_fd_area_cnt);
      for (ifaceIdx = 0; ifaceIdx < m_fd_area_cnt; ifaceIdx++) {
        if ((ifaceIdx >= AI3A_MAX_FD_METER_AREAS) ||
            (ifaceIdx >= MAX_AI3A_FD_COUNT)) {
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s()] face Count Idx(%d)/MAX_AI3A_FD_COUNT(%d)/"
            "AI3A_MAX_FD_METER_AREAS(%d) mismatch \n",
            __FUNCTION__, ifaceIdx, MAX_AI3A_FD_COUNT,
            AI3A_MAX_FD_METER_AREAS);
          break;
        }
        fd_area[ifaceIdx].left = pFaces->faces[ifaceIdx].rect[0];
        fd_area[ifaceIdx].right = pFaces->faces[ifaceIdx].rect[2];
        fd_area[ifaceIdx].top = pFaces->faces[ifaceIdx].rect[1];
        fd_area[ifaceIdx].bottom = pFaces->faces[ifaceIdx].rect[3];
        fd_area[ifaceIdx].weight = 1;

        // new FD info
        fd_area[ifaceIdx].id = pFaces->faces[ifaceIdx].id;
        fd_area[ifaceIdx].type = pFaces->faces_type[ifaceIdx];
        fd_area[ifaceIdx].motion[0] = pFaces->motion[ifaceIdx][0];
        fd_area[ifaceIdx].motion[1] = pFaces->motion[ifaceIdx][1];

        // landmark cv,rip,rop
        fd_area[ifaceIdx].landmark_cv = pFaces->fa_cv[ifaceIdx];
        fd_area[ifaceIdx].landmark_rip = pFaces->fld_rip[ifaceIdx];
        fd_area[ifaceIdx].landmark_rop = pFaces->fld_rop[ifaceIdx];

        if (pFaces->fa_cv[ifaceIdx] > 0) {
          // left eye, left/right
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X0] =
              pFaces->leyex0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y0] =
              pFaces->leyey0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X1] =
              pFaces->leyex1[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y1] =
              pFaces->leyey1[ifaceIdx];

          // left eye, up/down
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UX] =
              pFaces->leyeux[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UY] =
              pFaces->leyeuy[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DX] =
              pFaces->leyedx[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DY] =
              pFaces->leyedy[ifaceIdx];

          // right eye
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X0] =
              pFaces->reyex0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y0] =
              pFaces->reyey0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X1] =
              pFaces->reyex1[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y1] =
              pFaces->reyey1[ifaceIdx];

          // right eye, up/down
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UX] =
              pFaces->reyeux[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UY] =
              pFaces->reyeuy[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DX] =
              pFaces->reyedx[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DY] =
              pFaces->reyedy[ifaceIdx];

          // mouth
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X0] =
              pFaces->mouthx0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y0] =
              pFaces->mouthy0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X1] =
              pFaces->mouthx1[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y1] =
              pFaces->mouthy1[ifaceIdx];

          // nose
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_X0] =
              pFaces->nosex[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_Y0] =
              pFaces->nosey[ifaceIdx];
        }

        // FD area info
        fd_area[ifaceIdx].left =
            -1000 + fd_area[ifaceIdx].left * 2000 / i4tgwidth;
        fd_area[ifaceIdx].right =
            -1000 + fd_area[ifaceIdx].right * 2000 / i4tgwidth;
        fd_area[ifaceIdx].top =
            -1000 + fd_area[ifaceIdx].top * 2000 / i4tgheight;
        fd_area[ifaceIdx].bottom =
            -1000 + fd_area[ifaceIdx].bottom * 2000 / i4tgheight;

        // Gender
        fd_area[ifaceIdx].gender_info =
            pFaces->GenderLabel[ifaceIdx];

        if (pFaces->fa_cv[ifaceIdx] > 0) {
          // left eye
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X0] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y0] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X1] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y1] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UY] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DY] *
                  2000 / i4tgheight;

          // right eye
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X0] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y0] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X1] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y1] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UY] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DY] *
                  2000 / i4tgheight;

          // mouth
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X0] =
              -1000 + fd_area[ifaceIdx]
                              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X0] *
                          2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y0] =
              -1000 + fd_area[ifaceIdx]
                              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y0] *
                          2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X1] =
              -1000 + fd_area[ifaceIdx]
                              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X1] *
                          2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y1] =
              -1000 + fd_area[ifaceIdx]
                              .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y1] *
                          2000 / i4tgheight;

          // nose
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_X0] =
              -1000 + fd_area[ifaceIdx]
                              .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_X0] *
                          2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_Y0] =
              -1000 + fd_area[ifaceIdx]
                              .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_Y0] *
                          2000 / i4tgheight;
        }

        AI3A_LOG_IF(m_i4DgbLog,
            "[%s():Landmark][LEFT_EYE] Left: (%d,%d), Right:(%d,%d), "
            "Up:(%d,%d), Down:(%d,%d)\n",
            __FUNCTION__,
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X0],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y0],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_X1],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_Y1],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UX],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_UY],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DX],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_LEFT_EYE][AIFS_LANDMARK_DY]);

        AI3A_LOG_IF(m_i4DgbLog,
            "[%s():Landmark][RIGHT_EYE] Left: (%d,%d), Right:(%d,%d), "
            "Up:(%d,%d), Down:(%d,%d)\n",
            __FUNCTION__,
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X0],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y0],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_X1],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_Y1],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UX],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_UY],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DX],
            fd_area[ifaceIdx]
                .landmark[AIFS_LANDMARK_RIGHT_EYE][AIFS_LANDMARK_DY]);

        AI3A_LOG_IF(m_i4DgbLog,
                "[%s():Landmark][MOUTH] Left: (%d,%d), Right:(%d,%d)\n",
                __FUNCTION__,
                fd_area[ifaceIdx]
                    .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X0],
                fd_area[ifaceIdx]
                    .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y0],
                fd_area[ifaceIdx]
                    .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_X1],
                fd_area[ifaceIdx]
                    .landmark[AIFS_LANDMARK_MOUTH][AIFS_LANDMARK_Y1]);

        AI3A_LOG_IF(m_i4DgbLog,
                "[%s():Landmark][NOSE] Center: (%d,%d)\n", __FUNCTION__,
                fd_area[ifaceIdx]
                    .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_X0],
                fd_area[ifaceIdx]
                    .landmark[AIFS_LANDMARK_NOSE][AIFS_LANDMARK_Y0]);

        AI3A_LOG_IF(m_i4DgbLog,
                "[%s():Landmark] CV: %d, RIP: %d, ROP: %d \n", __FUNCTION__,
                fd_area[ifaceIdx].landmark_cv,
                fd_area[ifaceIdx].landmark_rip,
                fd_area[ifaceIdx].landmark_rop);

        AI3A_LOG_IF(m_i4DgbLog,
            "[%s():Modified] AWB FD meter area Idx:%d Left:%d Right:%d Top:%d "
            "Bottom:%d tg_size(%d/%d)\n",
            __FUNCTION__, ifaceIdx,
            fd_area[ifaceIdx].left, fd_area[ifaceIdx].right,
            fd_area[ifaceIdx].top, fd_area[ifaceIdx].bottom,
            i4tgwidth, i4tgheight);
        AI3A_LOG_IF(m_i4DgbLog,
            "[%s():Previous] AWB FD meter area Idx:%d Left:%d Right:%d Top:%d "
            "Bottom:%d\n",
            __FUNCTION__, ifaceIdx, pFaces->faces[ifaceIdx].rect[0],
            pFaces->faces[ifaceIdx].rect[1], pFaces->faces[ifaceIdx].rect[2],
            pFaces->faces[ifaceIdx].rect[3]);

        // m_bFaceAWBAreaChage = MTRUE;
      }
    }

  return MTRUE;
}

MINT32 Ai3aMgr::calSkipFrame(MINT32 real_fps, MINT32 target_fps) {
  MINT32 skipframe_ref = 0;
  if (real_fps > target_fps) {
    skipframe_ref = (((real_fps/target_fps) + 999)/1000) - 1;
  } else {
    skipframe_ref = 0;
  }
  return skipframe_ref;
}

MINT32 Ai3aMgr::savePreOutput() {
  int32_t label_size = sizeof(int32_t) * m_rAIAWBInfo.fs_output.fs_labelsize;
  int32_t fs_size = m_rAIAWBInfo.fs_output.fs_dumpsize;

  AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] aifs_thrd.update_result(%d)", __FUNCTION__,
        m_i4sensor_idx, aifs_thrd.update_result);

  if (aifs_thrd.update_result == 1) {
    m_pre_fs_output = m_rAIAWBInfo.fs_output;
    m_pre_fs_output.fs_buf = NULL;

    if ((fs_size > 0) && (m_rAIAWBInfo.fs_output.fs_buf != NULL)) {
      m_pre_AIFS_OutBuf = (unsigned char*)malloc(fs_size);

      if (m_pre_AIFS_OutBuf != NULL) {
        memcpy(m_pre_AIFS_OutBuf, m_rAIAWBInfo.fs_output.fs_buf, fs_size);
        m_pre_fs_output.fs_buf = m_pre_AIFS_OutBuf;
      }

      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] m_pre_fs_output.fs_buf: %p dumpsize(%d)", __FUNCTION__,
      m_i4sensor_idx, m_pre_fs_output.fs_buf, fs_size);
    } else {
      m_pre_fs_output.fs_output_valid = 0;
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] no valid fs_buf", __FUNCTION__, m_i4sensor_idx);
    }

    for (int32_t fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
      m_pre_fs_output.fs_r_buf[fd_cnt] = NULL;
      m_pre_fs_output.fs_g_buf[fd_cnt] = NULL;
      m_pre_fs_output.fs_b_buf[fd_cnt] = NULL;
      m_pre_fs_output.fs_y_buf[fd_cnt] = NULL;

      if ((label_size > 0) && (m_pre_fs_output.fs_output_valid == 1)) {
        m_pre_AIFS_RBuf[fd_cnt] =
          reinterpret_cast<int32_t *>(malloc(label_size));
        m_pre_AIFS_GBuf[fd_cnt] =
          reinterpret_cast<int32_t *>(malloc(label_size));
        m_pre_AIFS_BBuf[fd_cnt] =
          reinterpret_cast<int32_t *>(malloc(label_size));
        m_pre_AIFS_YBuf[fd_cnt] =
          reinterpret_cast<int32_t *>(malloc(label_size));

        memcpy(m_pre_AIFS_RBuf[fd_cnt],
          m_rAIAWBInfo.fs_output.fs_r_buf[fd_cnt], label_size);
        memcpy(m_pre_AIFS_GBuf[fd_cnt],
          m_rAIAWBInfo.fs_output.fs_g_buf[fd_cnt], label_size);
        memcpy(m_pre_AIFS_BBuf[fd_cnt],
          m_rAIAWBInfo.fs_output.fs_b_buf[fd_cnt], label_size);
        memcpy(m_pre_AIFS_YBuf[fd_cnt],
          m_rAIAWBInfo.fs_output.fs_y_buf[fd_cnt], label_size);

        m_pre_fs_output.fs_r_buf[fd_cnt] = m_pre_AIFS_RBuf[fd_cnt];
        m_pre_fs_output.fs_g_buf[fd_cnt] = m_pre_AIFS_GBuf[fd_cnt];
        m_pre_fs_output.fs_b_buf[fd_cnt] = m_pre_AIFS_BBuf[fd_cnt];
        m_pre_fs_output.fs_y_buf[fd_cnt] = m_pre_AIFS_YBuf[fd_cnt];

        AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] m_pre_AIFS_Buf[%d] R/G/B/Y(%p/%p/%p/%p) size(%lu)",
        __FUNCTION__, m_i4sensor_idx, fd_cnt,
        m_pre_fs_output.fs_r_buf[fd_cnt], m_pre_fs_output.fs_g_buf[fd_cnt],
        m_pre_fs_output.fs_b_buf[fd_cnt], m_pre_fs_output.fs_y_buf[fd_cnt],
        sizeof(int32_t) * m_i4FS_LabelbufSize);
      } else {
        m_pre_fs_output.fs_output_valid = 0;
        AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] no valid fs_rgb buf", __FUNCTION__, m_i4sensor_idx);
      }
    }

    memset(&m_pre_fs_output.ai3ao_cfg, 0, sizeof(ai3ao_t));
    m_pre_fs_output.ai3ao_release_id.clear();
    m_pre_fs_output.stat_buf = NULL;
    m_pre_fs_output.stat_size = 0;
    m_pre_fs_output.aao_magic_num = 0;
  }

  return MTRUE;
}

MINT32 Ai3aMgr::getPreOutput() {
  m_rAIAWBInfo.fs_output = m_pre_fs_output;
    AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] output(%p) R/G/B/Y(%p/%p/%p/%p)",
        __FUNCTION__, m_i4sensor_idx,
        m_rAIAWBInfo.fs_output.fs_buf,
        m_rAIAWBInfo.fs_output.fs_r_buf[0], m_rAIAWBInfo.fs_output.fs_g_buf[0],
        m_rAIAWBInfo.fs_output.fs_b_buf[0], m_rAIAWBInfo.fs_output.fs_y_buf[0]);
  return MTRUE;
}

MINT32 Ai3aMgr::clearPreOutput() {
  AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] output(%p) R/G/B/Y(%p/%p/%p/%p)",
        __FUNCTION__, m_i4sensor_idx,
        m_pre_AIFS_OutBuf,
        m_pre_AIFS_RBuf[0], m_pre_AIFS_GBuf[0],
        m_pre_AIFS_BBuf[0], m_pre_AIFS_YBuf[0]);

  memset(&m_pre_fs_output, 0, sizeof(m_pre_fs_output));

  if (m_pre_AIFS_OutBuf != NULL) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] free m_pre_AIFS_OutBuf: %p ", __FUNCTION__,
      m_i4sensor_idx, m_pre_AIFS_OutBuf);
    free(m_pre_AIFS_OutBuf);
    m_pre_AIFS_OutBuf = NULL;
  }

  for (int32_t fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
    if (m_pre_AIFS_RBuf[fd_cnt] != NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] free m_pre_AIFS_RBuf[%d]: %p", __FUNCTION__,
      m_i4sensor_idx, fd_cnt, m_pre_AIFS_RBuf[fd_cnt]);
      free(m_pre_AIFS_RBuf[fd_cnt]);
      m_pre_AIFS_RBuf[fd_cnt] = NULL;
    }
    if (m_pre_AIFS_GBuf[fd_cnt] != NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] free m_pre_AIFS_GBuf[%d]: %p", __FUNCTION__,
      m_i4sensor_idx, fd_cnt, m_pre_AIFS_GBuf[fd_cnt]);
      free(m_pre_AIFS_GBuf[fd_cnt]);
      m_pre_AIFS_GBuf[fd_cnt] = NULL;
    }
    if (m_pre_AIFS_BBuf[fd_cnt] != NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] free m_pre_AIFS_BBuf[%d]: %p", __FUNCTION__,
      m_i4sensor_idx, fd_cnt, m_pre_AIFS_BBuf[fd_cnt]);
      free(m_pre_AIFS_BBuf[fd_cnt]);
      m_pre_AIFS_BBuf[fd_cnt] = NULL;
    }
    if (m_pre_AIFS_YBuf[fd_cnt] != NULL) {
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] free m_pre_AIFS_YBuf[%d]: %p", __FUNCTION__,
      m_i4sensor_idx, fd_cnt, m_pre_AIFS_YBuf[fd_cnt]);
      free(m_pre_AIFS_YBuf[fd_cnt]);
      m_pre_AIFS_YBuf[fd_cnt] = NULL;
    }
  }

  return MTRUE;
}

int32_t Ai3aMgr::MEdbInit(const ai3a_init_info_t& ai3a_init_info) {
  m_i4sensor_idx = ai3a_init_info.sensor_idx;
  m_i4SensorDev = ai3a_init_info.sensor_dev;
  getPropInt("vendor.debug.ai3a_log.enable", &m_i4DgbLog, 0);
  getPropInt("vendor.ai3a.aaatrace.enable", &m_i4AAAtraceEnable, 0);
  // CAT Log
  getPropInt("vendor.autotesttool.enable", &m_i4DbgCatEnable, 0);
  // Log level
  getPropInt("vendor.debug.ai3a_mgr.log.level", &m_i4LogLevel, 0);
  switch (m_i4LogLevel) {
    case 0:
      m_i4LogLevel = AI3A_LOG_LV0 | AI3A_LOG_LV1;
      break;
    case 1:
      m_i4LogLevel = AI3A_LOG_LV1;
      break;
    case 2:
      m_i4LogLevel = AI3A_LOG_LV0 | AI3A_LOG_LV1 | AI3A_LOG_LV2;
      break;
    default:
      m_i4LogLevel =  AI3A_LOG_LV0 | AI3A_LOG_LV1 | AI3A_LOG_LV2;
      break;
  }

  memset(&m_me_result, 0, sizeof(ai3a_me_result_t));
  memset(&m_segcache_in, 0, sizeof(segcache_input_t));
  memset(&m_segcache_out, 0, sizeof(segcache_output_t));
  memset(&m_segcache_runtime_info, 0, sizeof(segcache_runtime_info_t));

  memset(&m_Featurebuff, 0, sizeof(feature_all_Param));
  if (m_FeatureDBINITFlag == MFALSE) {
    // FeatureDB init
    m_FeatureFuncSet.print = &ai3a_log_print;
    m_FeatureHelper.sensor_idx = m_i4sensor_idx;
    m_FeatureHelper.db_info.map_db_path =
      sqlitemod::getDBPathFromInstall(ai3a_init_info.db_path);
    m_FeatureHelper.db_info.parm_db_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_feature>(ai3a_init_info.db_path);
    m_FeatureHelper.dubug_func = m_FeatureFuncSet;
    FeatureUtil_Init_In pInit = { 0, 0, 0 };
    pInit.m_helper = &m_FeatureHelper;

    FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_INIT,
    reinterpret_cast<void*>(&pInit), sizeof(FeatureUtil_Init_In),
    NULL, 0);

    m_FeatureDBINITFlag = MTRUE;
  }

  return MTRUE;
}

int32_t Ai3aMgr::MEStart(const ai3a_start_info_t& ai3a_start_info) {
  if (m_i4ReadFeatureDbRes == MFALSE) {
    m_i4ReadFeatureDbRes = readAIFeatureDB(ai3a_start_info);
    AI3A_LOG_IF(m_i4DgbLog, "[%s] read AI feature DB result:%d\n",
      __FUNCTION__, m_i4ReadFeatureDbRes);

    if (m_i4ReadFeatureDbRes == MTRUE) {
      m_segcache_in.tuning_info.rgbsum_enable =
        m_Featurebuff.misc_group.cache_rgbsum_enable;
      m_segcache_in.tuning_info.rgbsum_thr1 =
        m_Featurebuff.misc_group.cache_rgbsum_thr1[0];
      m_segcache_in.tuning_info.rgbsum_thr2 =
        m_Featurebuff.misc_group.cache_rgbsum_thr2[0];
      m_segcache_in.tuning_info.rgbsum_thr3 =
        m_Featurebuff.misc_group.cache_rgbsum_thr3[0];
      m_segcache_in.tuning_info.me_enable =
        m_Featurebuff.misc_group.cache_me_enable;
      m_segcache_in.tuning_info.me_mip_thr =
        m_Featurebuff.misc_group.cache_me_mip_thr[0];
      m_segcache_in.tuning_info.me_AccumulateThl =
        m_Featurebuff.misc_group.cache_me_accumulate_thl;
      m_segcache_in.tuning_info.me_AccumulateShiftThl =
        m_Featurebuff.misc_group.cache_me_accumulate_shift_thl;
      m_segcache_in.tuning_info.me_HistogramStillBins =
        m_Featurebuff.misc_group.cache_me_histogram_still_bins;
      m_segcache_in.tuning_info.me_MotionCntLowThlRatio =
        m_Featurebuff.misc_group.cache_me_motion_cnt_low_thl_ratio;
      m_segcache_in.tuning_info.me_MotionCntHighThlRatio =
        m_Featurebuff.misc_group.cache_me_motion_cnt_high_thl_ratio;
    }
  }
  m_segcache_in.segcache_tg.x = 0;
  m_segcache_in.segcache_tg.y = 0;
  m_segcache_in.segcache_tg.width = m_i4tg_size_w;
  m_segcache_in.segcache_tg.height = m_i4tg_size_h;
  AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()][%d][done]rgbsum_enable(%d) rgbsum_thr1(%d) rgbsum_thr2(%d)"
      " rgbsum_thr3(%d) me_enable(%d) me_mip_thr(%d) tg_size: w/h(%d/%d)"
      " AccumulateThl(%d) AccumulateShiftThl(%d) HistogramStillBins(%d)"
      " MotionCntLowThlRatio(%d) MotionCntHighThlRatio(%d)",
      __FUNCTION__, m_i4sensor_idx,
      m_segcache_in.tuning_info.rgbsum_enable,
      m_segcache_in.tuning_info.rgbsum_thr1,
      m_segcache_in.tuning_info.rgbsum_thr2,
      m_segcache_in.tuning_info.rgbsum_thr3,
      m_segcache_in.tuning_info.me_enable,
      m_segcache_in.tuning_info.me_mip_thr,
      m_segcache_in.segcache_tg.width,
      m_segcache_in.segcache_tg.height,
      m_segcache_in.tuning_info.me_AccumulateThl,
      m_segcache_in.tuning_info.me_AccumulateShiftThl,
      m_segcache_in.tuning_info.me_HistogramStillBins,
      m_segcache_in.tuning_info.me_MotionCntLowThlRatio,
      m_segcache_in.tuning_info.me_MotionCntHighThlRatio);
  return MTRUE;
}

int32_t Ai3aMgr::MEInit(const ai3a_calc_info_t& ai3a_calc_info) {
  if (!m_segcache_param) {
    AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()][%d] i4SensorIdx :%d\n", __FUNCTION__,
               ai3a_calc_info.sensor_idx, ai3a_calc_info.sensor_idx);
      m_i4sensor_idx = ai3a_calc_info.sensor_idx;
      m_i4SensorDev = ai3a_calc_info.sensor_idx;
      m_segcache_ret = eSEGCACHE_RETURN_NONE;

      m_segcache_in.mei_L1.p_buf =
        ai3a_calc_info.ME_info.mei_L1.p_buf;
      m_segcache_in.mei_L1.fd =
        ai3a_calc_info.ME_info.mei_L1.fd;
      m_segcache_in.mei_L1.buf_size =
        ai3a_calc_info.ME_info.mei_L1.buf_size;
      m_segcache_in.mei_L1.buf_strides =
        ai3a_calc_info.ME_info.mei_L1.buf_strides;
      m_segcache_in.mei_L1.data_width =
        ai3a_calc_info.ME_info.mei_L1.data_width;
      m_segcache_in.mei_L1.data_height =
        ai3a_calc_info.ME_info.mei_L1.data_height;
      // layer 0 fmb buffer
      m_segcache_in.fmb_L0.p_buf =
        ai3a_calc_info.ME_info.fmb_L0.p_buf;
      m_segcache_in.fmb_L0.fd =
        ai3a_calc_info.ME_info.fmb_L0.fd;
      m_segcache_in.fmb_L0.buf_size =
        ai3a_calc_info.ME_info.fmb_L0.buf_size;
      m_segcache_in.fmb_L0.buf_strides =
        ai3a_calc_info.ME_info.fmb_L0.buf_strides;
      m_segcache_in.fmb_L0.data_width =
        ai3a_calc_info.ME_info.fmb_L0.data_width;
      m_segcache_in.fmb_L0.data_height =
        ai3a_calc_info.ME_info.fmb_L0.data_height;
      // layer 1 mv buffer
      m_segcache_in.mv_L0.p_buf =
        ai3a_calc_info.ME_info.mv_L0.p_buf;
      m_segcache_in.mv_L0.fd =
        ai3a_calc_info.ME_info.mv_L0.fd;
      m_segcache_in.mv_L0.buf_size =
        ai3a_calc_info.ME_info.mv_L0.buf_size;
      m_segcache_in.mv_L0.buf_strides =
        ai3a_calc_info.ME_info.mv_L0.buf_strides;
      m_segcache_in.mv_L0.data_width =
        ai3a_calc_info.ME_info.mv_L0.data_width;
      m_segcache_in.mv_L0.data_height =
        ai3a_calc_info.ME_info.mv_L0.data_height;
      // layer 1 mv buffer
      m_segcache_in.mv_L1.p_buf =
        ai3a_calc_info.ME_info.mv_L1.p_buf;
      m_segcache_in.mv_L1.fd =
        ai3a_calc_info.ME_info.mv_L1.fd;
      m_segcache_in.mv_L1.buf_size =
        ai3a_calc_info.ME_info.mv_L1.buf_size;
      m_segcache_in.mv_L1.buf_strides =
        ai3a_calc_info.ME_info.mv_L1.buf_strides;
      m_segcache_in.mv_L1.data_width =
        ai3a_calc_info.ME_info.mv_L1.data_width;
      m_segcache_in.mv_L1.data_height =
        ai3a_calc_info.ME_info.mv_L1.data_height;
      // confidence
      m_segcache_in.conf.p_buf =
        ai3a_calc_info.ME_info.conf.p_buf;
      m_segcache_in.conf.fd =
        ai3a_calc_info.ME_info.conf.fd;
      m_segcache_in.conf.buf_size =
        ai3a_calc_info.ME_info.conf.buf_size;
      m_segcache_in.conf.buf_strides =
        ai3a_calc_info.ME_info.conf.buf_strides;
      m_segcache_in.conf.data_width =
        ai3a_calc_info.ME_info.conf.data_width;
      m_segcache_in.conf.data_height =
        ai3a_calc_info.ME_info.conf.data_height;

      //*** segcache init
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] segcache init info me_mip_thr(%d) mei_L1.p_buf(%p)"
        " fmb_L0.p_buf(%p) mv_L0.p_buf(%p) mv_L1.p_buf(%p) conf.p_buf(%p) "
        "tg_size: w/h(%d/%d)", __FUNCTION__, m_i4sensor_idx,
        m_segcache_in.tuning_info.me_mip_thr, m_segcache_in.mei_L1.p_buf,
        m_segcache_in.fmb_L0.p_buf, m_segcache_in.mv_L0.p_buf,
        m_segcache_in.mv_L1.p_buf, m_segcache_in.conf.p_buf,
        m_segcache_in.segcache_tg.width, m_segcache_in.segcache_tg.height);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("segcache_init");
      m_segcache_param = AISEG::segcache_init(m_segcache_in, &m_segcache_out);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;
      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s][%d] segcache init done", __FUNCTION__, m_i4sensor_idx);
  }
  return MTRUE;
}

int32_t Ai3aMgr::getAi3aIspInfo(ai3a_isp_info_t &ai3a_isp_info) {
  ai3a_isp_info.segcache_hit = m_segcache_out.cache_hit;
  ai3a_isp_info.motionpixel = m_segcache_out.motionpixel;
  ai3a_isp_info.me_valid = m_segcache_out.me_valid;
  ai3a_isp_info.facing = m_i4SensorFacing;
  ai3a_isp_info.sensor_ori = m_i4SensorRot;

  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s][%d] sensor_ori(%d) sensor_facing(%d) [ME info] cache_hit(%d)"
    " motionpixel(%d) me_valid(%d)", __FUNCTION__, m_i4sensor_idx,
    ai3a_isp_info.sensor_ori, ai3a_isp_info.facing, ai3a_isp_info.segcache_hit,
    ai3a_isp_info.motionpixel, ai3a_isp_info.me_valid);
  return MTRUE;
}

int32_t Ai3aMgr::MEStop(const ai3a_stop_info_t& ai3a_stop_info) {
  if ((m_segcache_param) &&
      (m_segcache_runtime_info.segcache_me_result.is_valid)) {
    //*** segcache deinit
    if (m_i4AAAtraceEnable)
      AAA_TRACE_D("segcache_deinit");
    if (m_segcache_param)
      m_segcache_ret = AISEG::segcache_deinit(m_segcache_param);
    if (m_i4AAAtraceEnable)
      AAA_TRACE_END_D;
    m_segcache_param = NULL;
  }
  // feature DB
  if (m_i4ReadFeatureDbRes == MTRUE) {
    m_i4ReadFeatureDbRes = MFALSE;
  }
  memset(&m_segcache_in, 0, sizeof(segcache_input_t));
  memset(&m_segcache_out, 0, sizeof(segcache_output_t));
  memset(&m_segcache_runtime_info, 0, sizeof(segcache_runtime_info_t));
  AI3A_LOG_LV(AI3A_LOG_LV0, "[%s][%d] segcache_ret(%d)",
    __FUNCTION__, m_i4sensor_idx, m_segcache_ret);
  return MTRUE;
}

int32_t Ai3aMgr::MERun(const ai3a_calc_info_t& ai3a_calc_info) {
  if (ai3a_calc_info.sensor_idx != ai3a_calc_info.master_idx) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s][%d] [reg %d] - segcache skip ! i4SensorIdx = %d,"
      " m_i4MasterIdx = %d \n", __FUNCTION__, ai3a_calc_info.sensor_idx,
    ai3a_calc_info.magic_num, ai3a_calc_info.sensor_idx,
    ai3a_calc_info.master_idx);
    AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo_Runtime.ai3ao_id);

    return MTRUE;
  }

  // rgb sum
  m_segcache_runtime_info.r_avg_sum = ai3a_calc_info.r_avg_sum;
  m_segcache_runtime_info.gr_avg_sum = ai3a_calc_info.gr_avg_sum;
  m_segcache_runtime_info.gb_avg_sum = ai3a_calc_info.gb_avg_sum;
  m_segcache_runtime_info.b_avg_sum = ai3a_calc_info.b_avg_sum;

  m_segcache_runtime_info.segcache_me_result.is_valid =
    ai3a_calc_info.ME_info.is_valid;
  m_segcache_runtime_info.segcache_me_result.mag_num =
    ai3a_calc_info.ME_info.mag_num;
  m_segcache_runtime_info.segcache_me_result.time_stamp =
    ai3a_calc_info.ME_info.time_stamp;
  // layer 1 input Y buffer
  m_segcache_runtime_info.segcache_me_result.mei_L1.p_buf =
    ai3a_calc_info.ME_info.mei_L1.p_buf;
  m_segcache_runtime_info.segcache_me_result.mei_L1.fd =
    ai3a_calc_info.ME_info.mei_L1.fd;
  m_segcache_runtime_info.segcache_me_result.mei_L1.buf_size =
    ai3a_calc_info.ME_info.mei_L1.buf_size;
  m_segcache_runtime_info.segcache_me_result.mei_L1.buf_strides =
    ai3a_calc_info.ME_info.mei_L1.buf_strides;
  m_segcache_runtime_info.segcache_me_result.mei_L1.data_width =
    ai3a_calc_info.ME_info.mei_L1.data_width;
  m_segcache_runtime_info.segcache_me_result.mei_L1.data_height =
    ai3a_calc_info.ME_info.mei_L1.data_height;
  // layer 0 mv buffer
  m_segcache_runtime_info.segcache_me_result.mv_L0.p_buf =
    ai3a_calc_info.ME_info.mv_L0.p_buf;
  m_segcache_runtime_info.segcache_me_result.mv_L0.fd =
    ai3a_calc_info.ME_info.mv_L0.fd;
  m_segcache_runtime_info.segcache_me_result.mv_L0.buf_size =
    ai3a_calc_info.ME_info.mv_L0.buf_size;
  m_segcache_runtime_info.segcache_me_result.mv_L0.buf_strides =
    ai3a_calc_info.ME_info.mv_L0.buf_strides;
  m_segcache_runtime_info.segcache_me_result.mv_L0.data_width =
    ai3a_calc_info.ME_info.mv_L0.data_width;
  m_segcache_runtime_info.segcache_me_result.mv_L0.data_height =
    ai3a_calc_info.ME_info.mv_L0.data_height;
  // layer 1 mv buffer
  m_segcache_runtime_info.segcache_me_result.mv_L1.p_buf =
    ai3a_calc_info.ME_info.mv_L1.p_buf;
  m_segcache_runtime_info.segcache_me_result.mv_L1.fd =
    ai3a_calc_info.ME_info.mv_L1.fd;
  m_segcache_runtime_info.segcache_me_result.mv_L1.buf_size =
    ai3a_calc_info.ME_info.mv_L1.buf_size;
  m_segcache_runtime_info.segcache_me_result.mv_L1.buf_strides =
    ai3a_calc_info.ME_info.mv_L1.buf_strides;
  m_segcache_runtime_info.segcache_me_result.mv_L1.data_width =
    ai3a_calc_info.ME_info.mv_L1.data_width;
  m_segcache_runtime_info.segcache_me_result.mv_L1.data_height =
    ai3a_calc_info.ME_info.mv_L1.data_height;
  // confidence
  m_segcache_runtime_info.segcache_me_result.conf.p_buf =
    ai3a_calc_info.ME_info.conf.p_buf;
  m_segcache_runtime_info.segcache_me_result.conf.fd =
    ai3a_calc_info.ME_info.conf.fd;
  m_segcache_runtime_info.segcache_me_result.conf.buf_size =
    ai3a_calc_info.ME_info.conf.buf_size;
  m_segcache_runtime_info.segcache_me_result.conf.buf_strides =
    ai3a_calc_info.ME_info.conf.buf_strides;
  m_segcache_runtime_info.segcache_me_result.conf.data_width =
    ai3a_calc_info.ME_info.conf.data_width;
  m_segcache_runtime_info.segcache_me_result.conf.data_height =
    ai3a_calc_info.ME_info.conf.data_height;
  // layer 0 fmb buffer
  m_segcache_runtime_info.segcache_me_result.fmb_L0.p_buf =
    ai3a_calc_info.ME_info.fmb_L0.p_buf;
  m_segcache_runtime_info.segcache_me_result.fmb_L0.fd =
    ai3a_calc_info.ME_info.fmb_L0.fd;
  m_segcache_runtime_info.segcache_me_result.fmb_L0.buf_size =
    ai3a_calc_info.ME_info.fmb_L0.buf_size;
  m_segcache_runtime_info.segcache_me_result.fmb_L0.buf_strides =
    ai3a_calc_info.ME_info.fmb_L0.buf_strides;
  m_segcache_runtime_info.segcache_me_result.fmb_L0.data_width =
    ai3a_calc_info.ME_info.fmb_L0.data_width;
  m_segcache_runtime_info.segcache_me_result.fmb_L0.data_height =
    ai3a_calc_info.ME_info.fmb_L0.data_height;

  // fd info
  int32_t fd_count = 0;
  if (m_fd_area_cnt > MAX_AI3A_FD_COUNT)
    fd_count = MAX_AI3A_FD_COUNT;
  else
    fd_count = m_fd_area_cnt;

  //*** segcache run
  // fd info for segcache
  for (int32_t fd_idx = 0; fd_idx < fd_count; fd_idx++) {
    m_segcache_runtime_info.fd_area[fd_idx].left = fd_area[fd_idx].left;
    m_segcache_runtime_info.fd_area[fd_idx].top = fd_area[fd_idx].top;
    m_segcache_runtime_info.fd_area[fd_idx].right = fd_area[fd_idx].right;
    m_segcache_runtime_info.fd_area[fd_idx].bottom = fd_area[fd_idx].bottom;
    m_segcache_runtime_info.fd_area[fd_idx].weight = fd_area[fd_idx].weight;
    m_segcache_runtime_info.fd_area[fd_idx].score = fd_area[fd_idx].score;
    m_segcache_runtime_info.fd_area[fd_idx].id = fd_area[fd_idx].id;
    m_segcache_runtime_info.fd_area[fd_idx].type = fd_area[fd_idx].type;
    m_segcache_runtime_info.fd_area[fd_idx].motion[0] =
      fd_area[fd_idx].motion[0];
    m_segcache_runtime_info.fd_area[fd_idx].motion[1] =
      fd_area[fd_idx].motion[1];
    for (int32_t i = 0; i< SEGCACHE_LANDMARK_INDEX_NUM; i++) {
      for (int32_t j = 0; j < SEGCACHE_LANDMARK_POINT_NUM; j++) {
        m_segcache_runtime_info.fd_area[fd_idx].landmark[i][j] =
          fd_area[fd_idx].landmark[i][j];
      }
    }
    m_segcache_runtime_info.fd_area[fd_idx].landmark_cv =
      fd_area[fd_idx].landmark_cv;
    m_segcache_runtime_info.fd_area[fd_idx].landmark_rip =
      fd_area[fd_idx].landmark_rip;
    m_segcache_runtime_info.fd_area[fd_idx].landmark_rop =
      fd_area[fd_idx].landmark_rop;
    m_segcache_runtime_info.fd_area[fd_idx].gender_info =
      fd_area[fd_idx].gender_info;
  }

  // segcache lib run
  m_segcache_ret = AISEG::segcache_run
    (m_segcache_runtime_info, m_segcache_param, &m_segcache_out);

  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s][%d][req %d] segcache_run - segcache_hit(%d) motionpixel(%d)"
    " me_valid(%d) [ME]valid(%d) mv_L1.p_buf(%p) fmb_L0.p_buf(%p)"
    " [RGBsum] %lu/%lu/%lu/%lu [fmb_L0] width/height(%d/%d)",
    __FUNCTION__, ai3a_calc_info.sensor_idx,
    ai3a_calc_info.magic_num, m_segcache_out.cache_hit,
    m_segcache_out.motionpixel, m_segcache_out.me_valid,
    m_segcache_runtime_info.segcache_me_result.is_valid,
    m_segcache_runtime_info.segcache_me_result.mv_L1.p_buf,
    m_segcache_runtime_info.segcache_me_result.fmb_L0.p_buf,
    m_segcache_runtime_info.r_avg_sum,
    m_segcache_runtime_info.gr_avg_sum,
    m_segcache_runtime_info.gb_avg_sum,
    m_segcache_runtime_info.b_avg_sum,
    m_segcache_runtime_info.segcache_me_result.fmb_L0.data_width,
    m_segcache_runtime_info.segcache_me_result.fmb_L0.data_height);

  AI3A_LOG_IF(m_i4DbgCatEnable, "[CAT][AWB] sensor_index:%d "
    "lib_segcache_hit:%d lib_me_valid:%d "
    "me_info_valid:%d r_avg_sum:%lu gr_avg_sum:%lu "
    "gb_avg_sum:%lu b_avg_sum:%lu\n", m_i4sensor_idx,
    m_segcache_out.cache_hit, m_segcache_out.me_valid,
    m_segcache_runtime_info.segcache_me_result.is_valid,
    m_segcache_runtime_info.r_avg_sum,
    m_segcache_runtime_info.gr_avg_sum,
    m_segcache_runtime_info.gb_avg_sum,
    m_segcache_runtime_info.b_avg_sum);

  return MTRUE;
}
