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
#define LOG_TAG "aiseg_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

// Properties
#include <mtkcam-interfaces/utils/debug/Properties.h>

// NVRAM
#include <nvbuf_util.h>

// fd info
#include <faces.h>

#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

// for check MDLA
#include <fcntl.h>

#include <sys/types.h>
#define APUSYS_DBGFS_QUEUE_MDLA "/d/apusys_midware/device/mdla/queue"
#define APUSYS_DBGFS_QUEUE_VPU "/d/apusys_midware/device/vpu/queue"

#include <math.h>
#include <aiseg_mgr.h>

#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>

#include <private/aaa_utils.h>

// ulog
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <array>
#include <algorithm>
#include <vector>
#include <utility>
#include <map>

// db path
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

#define FILE_NAME_SIZE 64
#define AIAWB_FPS 15
#define AIAWB_FPS_CAP 5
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

CAM_ULOG_DECLARE_MODULE_ID(MOD_AISEG_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)


#define AI3A_LOG(fmt, arg...)                                    \
  do {                                                           \
    MY_LOGD(fmt, ##arg); \
  } while (0)

#define AI3A_LOG_LV(level, ...)                                     \
  do {                                                              \
     if (level & m_i4LogLevel) {                                    \
        if (1 == m_i4LogType) {                                     \
          MY_LOGI(__VA_ARGS__);                                     \
        } else {                                                    \
          MY_LOGD(__VA_ARGS__);                                     \
        }                                                           \
      }                                                            \
  } while (0)

#define AI3A_LOG_IF(cond, ...)                                      \
  do {                                                              \
    if (cond) {                                               \
      AI3A_LOG(__VA_ARGS__); \
    }                                                               \
  } while (0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#if 0
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define MY_INST_AISEG_MGR INST_T<AisegMgr>
static std::array<MY_INST_AISEG_MGR, SENSOR_IDX_MAX> gMultitonAisegMgr;
static int32_t default_dump = 0xFF;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AisegMgr* AisegMgr::getInstance(MINT32 const i4SensorIdx) {
  if ((i4SensorIdx >= SENSOR_IDX_MAX) || (i4SensorIdx < 0)) {
    // CAM_ULOGE("[%s] Unsupport sensor Index: %d\n", __FUNCTION__,
    // i4SensorIdx);
    return NULL;
  }

  MY_INST_AISEG_MGR& rSingleton = gMultitonAisegMgr[i4SensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AisegMgr>(i4SensorIdx);
  });

  return rSingleton.instance.get();
}
#else

static std::map<int32_t, std::shared_ptr<AisegMgr>> g_multiton;
static std::mutex g_multition_lock = {};
static int32_t m_cap_init_user = 0;
static std::shared_ptr<NSCam::Utils::SensorProvider> SensorProvider_cap = NULL;
// for cap AISeg ndd
static unsigned char* m_cap_ndd_semantic[AIOUTPUT_BUF_NUM];
static unsigned char* m_cap_ndd_person[AIOUTPUT_BUF_NUM];
static uint32_t m_cap_ndd_semantic_idx;
static uint32_t m_cap_ndd_person_idx;
static int32_t m_cap_maxSize;
static std::mutex algo_init;
static int32_t m_algo_init_done = 0;

std::shared_ptr<AisegMgr> AisegMgr::getInstance(int32_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multition_lock);
  auto iter = g_multiton.find(sensor_idx);
  if (iter != g_multiton.end()) {
    return iter->second;
  } else {
    g_multiton[sensor_idx] = std::make_unique<AisegMgr>(sensor_idx);
    return g_multiton[sensor_idx];
  }
}

#endif



//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AisegMgr::AisegMgr(MINT32 const i4SensorIndex)
    : m_i4DgbLog(0),
      m_i4LogLevel(0),
      m_i4LogType(0),
      m_i4ptr_log(0),
      m_i4DbgCatEnable(0),
      m_i4DumpCrzoEnable(0),
      m_i4DumpdbgEnable(0),
      m_i4DumpMapEnable(0),
      m_i4DumpFaOutEnable(0),
      m_i4DumpAISAbinEnable(0),
      m_i4DumpGaOutEnable(0),
      m_i4NDDDumpAISAEnable(0),
      m_i4NDDDumpAIGAEnable(0),
      m_i4DumpCapEnable(0),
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
      m_i4SensorRot(-1),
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
      m_i4MaxFPS(30),
      m_i4RealFPS(30),
      m_u4ExposureTime(1),
      m_i4Ori(0),
      m_i4ai3ao_size_w(AISEG_AI3AO_WIDTH),
      m_i4ai3ao_size_h(AISEG_AI3AO_HEIGHT),
      m_bAdbAIAWBenable(MTKCAM_AIAWB_SUPPORT),
      m_i4ReadFeatureDbRes(0),
      m_i4ManualOrientation(0),
      m_i4ManualOrientationEnable(0),
      m_i4orientation(0),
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
      m_sensor_idx(i4SensorIndex),
      m_i4MasterIdx(-1),
      m_i4SensorDev(0),
      m_FeatureDBINITFlag(0),
      m_aiseg_testbuf(NULL),
      m_aiseg_outbuf(NULL),
      m_aiseg_listener(NULL),
      m_ndd_enable(0),
      m_dump_count(0),
      m_i4suspend(0),
      m_cache_hit(0),
      m_cache_fps(CACHE_FPS),
#if ME_ENABLE
      m_sp_me_cli(NULL),
#endif
      is_wait_finish_notified(0),
      m_p_cap_param(NULL),
      m_genderNum(0),
      m_poseNum(0),
      m_landmarkNum(0),
      m_p1_map_num(P1_MAP_NUM),
      m_p2_map_num(0),
      m_is_skip(0),
      m_lib_status(0),
      m_test_mode(0),
      m_test_dropframe(0),
      m_test_initfail(0) {
  memset(&m_rAIInfo, 0, sizeof(AIInfo_T));
  memset(&m_rP1GGM_AEInfo, 0, sizeof(p1ggm_input_t));
  memset(&m_rP1GGMsetting, 0, sizeof(p1ggm_setting_t));
  memset(&m_p1ggm_input, 0, sizeof(P1GGM_NVRAM_T));
  memset(&m_rAIAWBInfo, 0, sizeof(aiseg_info_t));
  memset(&m_ai3ao_crop, 0, sizeof(ai3ao_crop_t));

  memset(m_AISA_OutBuf, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(m_AISA_OutBuf_2, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(m_AIFS_OutBuf, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(m_AIGA_OutBuf, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(fd_area, 0, AISEG_MAX_FD_METER_AREAS * sizeof(aiseg_fd_area_t));
  memset(m_cap_ndd_semantic, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  memset(m_cap_ndd_person, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));

  memset(&m_semantic_ndd, 0, sizeof(aiseg_buf_t));
  memset(&m_person_ndd, 0, sizeof(aiseg_buf_t));

  memset(&aisa_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aiga_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aifs_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aisa_cap, 0, sizeof(AITHREAD_CTRL_T));

  memset(&m_Featurebuff, 0, sizeof(feature_all_Param));
  memset(&m_FeatureHelper, 0, sizeof(FeatureUtil_Helper));
  memset(&m_FeatureFuncSet, 0, sizeof(FeatureUtil_FuncSet));

  memset(&m_p1ggm_out, 0, sizeof(m_p1ggm_out));

  memset(&m_me_result, 0, sizeof(aiseg_me_result_t));

  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    memset(&m_map_ndd[i], 0, sizeof(aiseg_buf_t));
    memset(&m_ndd_OutBuf[i][0], 0,
      AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  }

  vpubuff_info = {};

  for (int32_t idx = 0; idx < AIOUTPUT_BUF_NUM; idx++) {
    for (int32_t fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
        m_AIFS_RBuf[idx][fd_cnt] = NULL;
        m_AIFS_GBuf[idx][fd_cnt] = NULL;
        m_AIFS_BBuf[idx][fd_cnt] = NULL;
        m_AIFS_YBuf[idx][fd_cnt] = NULL;
    }
  }
  sem_init(&(m_sem_suspend), 0, 0);

  m_i4DumpCapEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpCap.enable", 0);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AisegMgr::~AisegMgr() {
  // FeatureDB delete
  FeatureUtil_Delete_In pDelete = { 0, 0 };
  pDelete.m_helper = &m_FeatureHelper;
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_UNINIT,
  reinterpret_cast<void*>(&pDelete), sizeof(FeatureUtil_Delete_In),
  NULL, 0);

  AI3A_LOG("[%d] deconstruct aisegmgr\n",
    m_sensor_idx);
}

int32_t aiseg_log_print(int cond, const char* format, ...) {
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

int32_t AisegMgr::Init(const aiseg_mgr_init_t& init_info) {
  // test mode
  m_test_mode = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.enable", 0);
  m_test_dropframe = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.dropframe", 1);
  m_test_initfail = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.initfail", 0);

  AI3A_LOG("[%d] sensor_idx :%d\n",
           init_info.sensor_idx, init_info.sensor_idx);

  m_sensor_idx = init_info.sensor_idx;

  m_i4DgbLog = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_log.enable", 0);

  // dump crzo
  m_i4DumpCrzoEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpCrzo.enable", 0);
  // dump debug output (VPU output)
  m_i4DumpdbgEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpdbg.enable", 0);
  // dump map
  m_i4DumpMapEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpMap.enable", 0);
  // dump latest map
  m_i4DumpAISAbinEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpAISAbin.enable", 0);
  // dump ga output
  m_i4DumpGaOutEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpGA.enable", 0);
  // dump fa output
  m_i4DumpFaOutEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpFA.enable", 0);
  // NDD dump AISA
  m_i4NDDDumpAISAEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.NDDdumpAISA.enable", 0);
  // NDD dump AIGA
  m_i4NDDDumpAIGAEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.NDDdumpAIGA.enable", 0);
  m_i4AAAtraceEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.aaatrace.enable", 0);
  // CAT Log
  m_i4DbgCatEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.autotesttool.enable", 0);
  // Log level
  m_i4LogLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.ai3a_mgr.log.level", 0);
  // Log type
  m_i4LogType = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_hal.log.type", 0);
  // ptr log
  m_i4ptr_log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_ptr_log.enable", 0);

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

  return MTRUE;
}

int32_t AisegMgr::Uninit(const aiseg_mgr_uninit_t& ai3a_uninit_info) {
  // reset
  aisa_thrd.cap_fps = aisa_thrd.pv_fps = aiga_thrd.cap_fps = aiga_thrd.pv_fps
  = aifs_thrd.cap_fps = aifs_thrd.pv_fps = AIAWB_FPS;

  aisa_thrd.skipframe_ref = 0;
  aiga_thrd.skipframe_ref = 0;
  aifs_thrd.skipframe_ref = 0;

  aisa_thrd.skipframe = 0;
  aiga_thrd.skipframe = 0;
  aifs_thrd.skipframe = 0;
  AI3A_LOG("[%d] p_aimember = %p , p_param = %p \n",
    m_sensor_idx, m_pAimember, m_pParam);

  return MTRUE;
}

int32_t AisegMgr::readAIFeatureDB(const aiseg_db_key_t& db) {
  feature_db_ParamMap feature_DBKeyStatus = { 0 };
  feature_db_ParamMap feature_paramMap = { 0 };
  feature_db_all_ParamPtr feature_paramData = { 0 };

  feature_paramMap.db_CustomIDFeature = db.db_custom_00;
  feature_paramMap.db_ProjectIDFeature = db.db_project;
  feature_paramMap.db_SensorIDFeature = db.db_sensor_id;
  feature_paramMap.db_ActionIDFeature = db.db_action;
  feature_paramMap.db_SensorModeIDFeature = db.db_sensor_mode;
  feature_paramMap.db_AppIDFeature = db.db_app;
  feature_paramMap.db_FeatureParamID = 0;
  feature_paramMap.db_CameraModuleIDFeature = db.db_camera_module;
  feature_paramMap.db_SensorFeatureIDFeature =
    db.db_sensor_feature;
  feature_paramMap.db_CustomFeatureIDFeature =
    db.db_custom_feature;
  feature_paramMap.db_CustomFeature2IDFeature =
    db.db_custom_feature2;
  feature_paramMap.db_AppSizeIDFeature = db.db_app_size;
  feature_paramMap.db_FeatureIDFeature = db.db_feature;
  feature_paramMap.db_YUVSizeIDFeature = db.db_YUVSize;
  feature_paramMap.db_FPSIDFeature = db.db_FPS;

  AI3A_LOG_IF(m_i4DgbLog, "paramMap:(%zu)(%d,%d,%d,%d,%d,%d,"
    "%d,%d,%d,%d,%d,%d,%d,%d)\n",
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
    feature_paramMap.db_CustomFeature2IDFeature,
    feature_paramMap.db_AppSizeIDFeature,
    feature_paramMap.db_FeatureIDFeature,
    feature_paramMap.db_YUVSizeIDFeature,
    feature_paramMap.db_FPSIDFeature);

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
   "[feature_db] DBKeyStatus:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
                              feature_DBKeyStatus.db_CustomIDFeature,
                              feature_DBKeyStatus.db_ProjectIDFeature,
                              feature_DBKeyStatus.db_SensorIDFeature,
                              feature_DBKeyStatus.db_ActionIDFeature,
                              feature_DBKeyStatus.db_SensorModeIDFeature,
                              feature_DBKeyStatus.db_AppIDFeature,
                              feature_DBKeyStatus.db_CameraModuleIDFeature,
                              feature_DBKeyStatus.db_SensorFeatureIDFeature,
                              feature_DBKeyStatus.db_CustomFeatureIDFeature,
                              feature_DBKeyStatus.db_CustomFeature2IDFeature,
                              feature_DBKeyStatus.db_AppSizeIDFeature,
                              feature_DBKeyStatus.db_FeatureParamID,
                              feature_DBKeyStatus.db_FeatureIDFeature,
                              feature_paramMap.db_YUVSizeIDFeature,
                              feature_paramMap.db_FPSIDFeature);

  AI3A_LOG_IF(m_i4DgbLog,
   "[feature_db] mode/lowthr/contrasttbl:(%d,%d,%d)\n",
                              m_Featurebuff.misc_group.mode,
                              m_Featurebuff.misc_group.lowcontrastthr,
                              m_Featurebuff.misc_group.contrastwttbl[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[feature_db] lvtbltbl/smoothen/waitaestable:(%d,%d,%d)\n",
                              m_Featurebuff.misc_group.lvwttbl[5],
                              m_Featurebuff.misc_group.smoothenable,
                              m_Featurebuff.misc_group.waitaestable);
  AI3A_LOG_IF(m_i4DgbLog, "[feature_db] speed/flareen:(%d,%d)\n",
                              m_Featurebuff.misc_group.speed,
                              m_Featurebuff.misc_group.flareenable);
  AI3A_LOG_IF(m_i4DgbLog,
    "[feature_db] aisegenable:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
                      m_Featurebuff.aisegenable_group.enable,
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
   "[feature_db] aiawbenable_group:(%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
                      m_Featurebuff.aiawbenable_group.enable,
                      m_Featurebuff.aiawbenable_group.isothr,
                      m_Featurebuff.aiawbenable_group.lvthr,
                      m_Featurebuff.aiawbenable_group.countthr,
                      m_Featurebuff.aiawbenable_group.modelname,
                      m_Featurebuff.aiawbenable_group.capfps,
                      m_Featurebuff.aiawbenable_group.pvfps,
                      m_Featurebuff.aiawbenable_group.boostvalue,
                      m_Featurebuff.aiawbenable_group.deadline);
  AI3A_LOG_IF(m_i4DgbLog,
  "[feature_db] aiawbenable_sensorcal:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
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
    "[feature_db] aifsenable:(%d,%d,%d,%d,%d,%d,%d,%d,"
                          "%d,%d,%d,%d,%d,%d)\n",
                      m_Featurebuff.aifsenable_group.enable,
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
   "[feature_db] aifsenable_fdwinMinSize:(%d,%d,%d)\n",
                      m_Featurebuff.aifsenable_group.fdwinMinSize[0],
                      m_Featurebuff.aifsenable_group.fdwinMinSize[1],
                      m_Featurebuff.aifsenable_group.fdwinMinSize[2]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[feature_db] aifsenable_fdwinLeftPadding:(%d,%d,%d,%d,%d,%d)\n",
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinLeftPadding[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[feature_db] aifsenable_fdwinRightPadding:(%d,%d,%d,%d,%d,%d)\n",
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinRightPadding[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[feature_db] aifsenable_fdwinTopPadding:(%d,%d,%d,%d,%d,%d)\n",
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinTopPadding[5]);
  AI3A_LOG_IF(m_i4DgbLog,
   "[feature_db] aifsenable_fdwinBottomPadding:(%d,%d,%d,%d,%d,%d))\n",
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[0],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[1],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[2],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[3],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[4],
                      m_Featurebuff.aifsenable_group.fdwinBottomPadding[5]);
  return MTRUE;
}

int32_t AisegMgr::Start(aiseg_mgr_start_t& start_info) {
  AI3A_LOG("[%d] AISA_state = %d,"
    " m_eAIGA_state = %d \n",
    m_sensor_idx, aisa_thrd.state, aiga_thrd.state);

  // read DB parameter
  readDBparam(start_info.db_key);

  start_info.slave_fps = aisa_thrd.slave_fps;

  m_rAIInfo.i4SensorIdx = m_sensor_idx;
  for (int idx = 0; idx < P1GGM_TBL_SIZE; idx++) {
    m_rP1GGMsetting.i4GGMtable[idx] =
    g_def_p1ggm_nvram.curve_param.enc_nvram_p1ggm[0][idx];
  }

  // Clear m_eAWBFDArea content
  memset(&fd_area, 0, sizeof(fd_area));
  m_fd_area_cnt = 0;
  m_genderNum = 0;
  m_poseNum = 0;
  m_landmarkNum = 0;

  m_rAIAWBInfo.fd_num = 0;
  memset(&m_rAIAWBInfo.fd_area, 0, sizeof(aiseg_fd_area_t));
  m_rAIAWBInfo.genderNum = 0;
  m_rAIAWBInfo.poseNum = 0;
  m_rAIAWBInfo.landmarkNum = 0;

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
  aisa_cap.runtime_enable = 1;
  aisa_cap.runtime_count = 0;
  aisa_cap.runtime_skip = 0;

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

  m_dump_count = m_dump_count + 1;

  // get ai3ao listener
  m_aiseg_listener = start_info.aiseg_listener;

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

  // sensor provider for acce to calculate orientation
  if (mpSensorProvider == NULL) {
    mpSensorProvider = NSCam::Utils::SensorProvider::createInstance(LOG_TAG);

    if (mpSensorProvider != NULL) {
      MUINT32 interval = 60;

      if (mpSensorProvider->enableSensor(NSCam::Utils::SENSOR_TYPE_ACCELERATION,
                                         interval)) {
        AI3A_LOG("Enable SensorProvider success");
      } else {
        CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
                  "Enable SensorProvider fail");
      }
    }
  }
#if ME_ENABLE
  // me client : get me info for aiseg cache
  is_wait_finish_notified = MFALSE;
  std::function<void(eMENotifyEvt)> fn_MECli = [] (eMENotifyEvt) evt {
    switch (evt) {
     case ME_NOTIFY_WAIT_FINISH:
      AI3A_LOG("[%d] fn_MECli called: evt(%d)", m_sensor_idx, evt);
      is_wait_finish_notified = MTRUE;
      break;
     default:
      break;
    }
  };
  m_sp_me_cli = MECli::createInstance("AISeg", m_sensor_idx, fn_MECli);
  if (m_sp_me_cli)
    MECli::registerME(m_sp_me_cli);
#endif

  // check AOV enable setting
  m_i4AovEnable  = start_info.aov_enable;
  if (m_i4AovEnable) {
    AI3A_LOG("[%d] AOV is enabled: seg_en(%d->0) e2e_en(%d->0) "
      "fs_en(%d->0))", m_sensor_idx,
      aisa_thrd.enable, aiga_thrd.enable, aifs_thrd.enable);
    aisa_thrd.enable = 0;
    aiga_thrd.enable = 0;
    aifs_thrd.enable = 0;
  }

  if (!aisa_thrd.enable) {
    aisa_thrd.state = m_rAIInfo.eSaState = AI3A_STATE_MAX;
    AI3A_LOG("[%d] SEG en(%d) AISA_state = %d \n",
    m_sensor_idx, aisa_thrd.enable, aisa_thrd.state);
  }

  // get tg size
  m_i4tg_size_w = start_info.tg_size_w;
  m_i4tg_size_h = start_info.tg_size_h;

  m_ai3ao_crop.crop_rect_x = 0;
  m_ai3ao_crop.crop_rect_width = m_i4tg_size_w;
  m_ai3ao_crop.crop_rect_y = 0;
  m_ai3ao_crop.crop_rect_height = m_i4tg_size_h;

  // set sensor orientation and facing
#if 0
  Ori_T ori = {};
  ori.i4SensorOrientation = start_info.sensor_orientation;
  ori.i4Facing = start_info.sensor_facing;
  setOriInfo(ori);
#endif

  if (m_pP1ggmParam == NULL) {
    if (m_i4AAAtraceEnable)
      AISEG_TRACE_D("p1ggm_init");
    m_pP1ggmParam = AISEG::p1ggm_init(m_p1ggm_input);

    if (m_i4AAAtraceEnable)
      AISEG_TRACE_END_D;
  }

  // get aiseg map num
  m_p1_map_num = (aisa_thrd.enable) ? (P1_MAP_NUM) : 0;
  m_p2_map_num = start_info.p2_map_num;

  AI3A_LOG(
      "[%d][done]AISA_state(%d) AIGA_state(%d) AIFS_state(%d)"
      " m_pP1ggmParam (%p) tgsize(%d/%d) [map_num] p1(%d) p2(%d)"
      " [SEG] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d) modelname(%d)"
      " [E2E] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d)"
      " [FS] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d)"
      " fd_num(%d) fd_range(%d)"
      " [AISA_CAP] en(%d) isoThr(%d) modelname(%d)"
      " [Cache] hit(%d) fps(%d)",
      m_sensor_idx,
      aisa_thrd.state, aiga_thrd.state, aifs_thrd.state,
      m_pP1ggmParam, m_i4tg_size_w, m_i4tg_size_h, m_p1_map_num, m_p2_map_num,
      aisa_thrd.enable, aisa_thrd.runtime_iso_thr, aisa_thrd.runtime_cnt_thr,
      aisa_thrd.pv_fps, aisa_thrd.cap_fps, aisa_thrd.modelname,
      aiga_thrd.enable, aiga_thrd.runtime_iso_thr, aiga_thrd.runtime_cnt_thr,
      aiga_thrd.pv_fps, aiga_thrd.cap_fps,
      aifs_thrd.enable, aifs_thrd.runtime_iso_thr, aifs_thrd.runtime_cnt_thr,
      aifs_thrd.pv_fps, aifs_thrd.cap_fps,
      m_i4support_fd_num, m_i4support_fd_range,
      aisa_cap.enable, aisa_cap.runtime_iso_thr, aisa_cap.modelname,
      m_cache_hit, m_cache_fps);

  AI3A_LOG_IF(m_i4DgbLog,
      "[%d] sizeof(P1GGM_NVRAM_T):%zu/%d/%d/%zu, %d/%d/%d/%d/%d/%d/%d/%d",
      m_sensor_idx,
      sizeof(p1ggm_curve_param_t), P1GGM_TBL_NUM, P1GGM_TBL_SIZE,
      sizeof(int), m_p1ggm_input.curve_param.enc_nvram_p1ggm[0][0],
      m_p1ggm_input.curve_param.enc_nvram_p1ggm[0][1],
      m_p1ggm_input.curve_param.enc_nvram_p1ggm[0][2],
      m_p1ggm_input.curve_param.enc_nvram_p1ggm[0][3],
      m_p1ggm_input.curve_param.enc_nvram_p1ggm[1][252],
      m_p1ggm_input.curve_param.enc_nvram_p1ggm[1][253],
      m_p1ggm_input.curve_param.enc_nvram_p1ggm[1][254],
      m_p1ggm_input.curve_param.enc_nvram_p1ggm[1][255]);

  aisa_thrd.adb_disable = NSCam::Utils::Properties::property_get_int32
    ("vendor.debug.aisa.disable", 0);
  aiga_thrd.adb_disable = NSCam::Utils::Properties::property_get_int32
    ("vendor.debug.aiga.disable", 0);
  aifs_thrd.adb_disable = NSCam::Utils::Properties::property_get_int32
    ("vendor.debug.aifs.disable", 0);

  // check ndd is enable
  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  m_ndd_enable = ((ndd != NULL) && ndd->is_enable_ndd()) ? 1 : 0;

  return MTRUE;
}

int32_t AisegMgr::Stop(const aiseg_mgr_stop_t& ai3a_stop_info) {
  AI3A_LOG(
      "[%d] AISA_state(%d) m_eAIGA_state(%d), p_aimember(%p) p_param (%p) "
      "m_pP1ggmParam(%p) lib_status(0x%x)\n",
      m_sensor_idx,
      aisa_thrd.state, aiga_thrd.state, m_pAimember, m_pParam,
      m_pP1ggmParam, m_lib_status);

  // destroy sensor provider
  if (mpSensorProvider != NULL) {
    mpSensorProvider->disableSensor(NSCam::Utils::SENSOR_TYPE_ACCELERATION);
    mpSensorProvider = NULL;
  }
#if ME_ENABLE
  // unregister me client
  if (m_sp_me_cli) {
    MECli::unregisterME(m_sp_me_cli);
    m_sp_me_cli = NULL;
    is_wait_finish_notified = MFALSE;
  }
#endif
  if (m_pP1ggmParam != NULL) {
    AISEG::p1ggm_deinit(m_pP1ggmParam);
    m_pP1ggmParam = NULL;
  }

  // SA stop
  {
    std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);

    if (m_test_mode && m_test_initfail) {
      AI3A_LOG("[%d] test init fail", m_sensor_idx);
      aiseg_info_t aiseg_info = {};
      if (m_pParam) {
        m_rAIInfo.eSaState = AI3A_STATE_UNINIT;
        ThreadAISEG::getInstance(m_pThreadAI3A_Seg)
          ->postCmd(NULL, AI3A_THREAD_SEG, m_rAIInfo);
      } else {
        m_rAIInfo.eSaState = AI3A_STATE_READYTOINIT;
      }
    } else if (aisa_thrd.state == AI3A_STATE_INIT) {
      if (aisa_thrd.enable && (!aisa_thrd.adb_disable)) {
        m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_UNINIT;
        m_rAIInfo.p_param = m_pParam;

        if ((m_pParam != NULL) && (m_pThreadAI3A_Seg != NULL))  {
          ThreadAISEG::getInstance(m_pThreadAI3A_Seg)
            ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo);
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
        ThreadAISEG::getInstance(m_pThreadAI3A_Seg)
          ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo);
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
          ThreadAISEG::getInstance(m_pThreadAI3A_E2E)
            ->postCmd(NULL, AI3A_THREAD_E2E, m_rAIInfo);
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
        ThreadAISEG::getInstance(m_pThreadAI3A_E2E)
          ->postCmd(NULL, AI3A_THREAD_E2E, m_rAIInfo);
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
          ThreadAISEG::getInstance(m_pThreadAI3A_FS)
            ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo);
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
        ThreadAISEG::getInstance(m_pThreadAI3A_FS)
          ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo);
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

  AI3A_LOG(
      "[%d] before wait: AISA_state(%d) AIGA_state(%d) AIFS_state(%d) "
      "p_aimember(%p) p_param(%p) Aifsmember(%p) m_pP1ggmParam(%p)\n",
      m_sensor_idx,
      aisa_thrd.state, aiga_thrd.state, aifs_thrd.state,
      m_pAimember, m_pParam, m_pAifsmember, m_pP1ggmParam);

  // feature DB
  if (m_i4ReadFeatureDbRes == MTRUE) {
    m_i4ReadFeatureDbRes = MFALSE;
  }

  // SA wait
  if (m_pThreadAI3A_Seg != NULL) {
    if ((m_pParam != NULL) || (aisa_thrd.state == AI3A_STATE_WAIT_UNINIT)) {
      AI3A_LOG("[%d][AISA]wait -- lib_status(0x%x)\n",
        m_sensor_idx, m_lib_status);
      sem_wait(&aisa_thrd.sem_stop);
    }
  } else {
    AI3A_LOG(
      "[%d] m_pThreadAI3A_Seg is NULL !\n", m_sensor_idx);
  }

  // GA wait
  if (m_pThreadAI3A_E2E != NULL) {
    if ((m_pAimember != NULL) || (aiga_thrd.state == AI3A_STATE_WAIT_UNINIT)) {
      AI3A_LOG("[%d][AIGA]wait --\n", m_sensor_idx);
      sem_wait(&aiga_thrd.sem_stop);
    }
  } else {
    AI3A_LOG(
      "[%d] m_pThreadAI3A_E2E is NULL !\n", m_sensor_idx);
  }

  // FS wait
  if (m_pThreadAI3A_FS != NULL) {
    if ((m_pAifsmember != NULL) ||
       (aifs_thrd.state == AI3A_STATE_WAIT_UNINIT)) {
      AI3A_LOG("[%d][AIFS]wait --\n", m_sensor_idx);
      sem_wait(&aifs_thrd.sem_stop);
    }
  } else {
    AI3A_LOG(
      "[%d] m_pThreadAI3A_Fs is NULL !\n", m_sensor_idx);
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

  // release all ai3ao buffer
  if (aisa_ai3ao_id.size() > 0) {
    AI3A_LOG("[%d] ai3ao_used_num (%ld) > 0\n",
      m_sensor_idx, aisa_ai3ao_id.size());
    for (auto &v : aisa_ai3ao_id) {
      notifyAi3ao(v);
      AI3A_LOG("[%d] notifyAi3ao ai3ao id (%#lx)\n",
        m_sensor_idx, v);
    }
    aisa_ai3ao_id.erase(aisa_ai3ao_id.begin(), aisa_ai3ao_id.end());
  }

  AI3A_LOG(
    "[%d][done] - AISA_state(%d) AIGA_state(%d) AIFS_state(%d) \n",
    m_sensor_idx,
    aisa_thrd.state, aiga_thrd.state, aifs_thrd.state);

  // clear stt sp
  m_rAIInfo.ga_sp = NULL;
  m_rAIInfo.fa_sp = NULL;

  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    m_rAIInfo.map_buf[i].semantic_buf = NULL;
    m_rAIAWBInfo.map_buf[i].semantic_buf = NULL;
  }

  // reset output buffer
  m_rAIInfo.map_sp = NULL;
  memset(&m_rAIInfo, 0, sizeof(AIInfo_T));
  memset(&m_rP1GGM_AEInfo, 0, sizeof(p1ggm_input_t));
  memset(&m_rP1GGMsetting, 0, sizeof(p1ggm_setting_t));
  m_rAIAWBInfo.map_sp = NULL;
  memset(&m_rAIAWBInfo, 0, sizeof(aiseg_info_t));
  memset(&m_ai3ao_crop, 0, sizeof(ai3ao_crop_t));

  // reset aithread control state
  memset(&aisa_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aiga_thrd, 0, sizeof(AITHREAD_CTRL_T));
  memset(&aifs_thrd, 0, sizeof(AITHREAD_CTRL_T));

  m_lib_status = 0;

  return MTRUE;
}

int32_t AisegMgr::Config(const aiseg_mgr_config_t& ai3a_config_info) {
  // reset
  m_rAIAWBInfo.p_sa_buf = NULL;
  m_rAIAWBInfo.p_sa_buf2 = NULL;
#if 0
  m_rAIAWBInfo.p_ga_buf = NULL;
  m_rAIAWBInfo.fs_output.fs_buf = NULL;
  for (int32_t i = 0; i < AIFA_MAX_FD_SUPPORT; i++) {
    m_rAIAWBInfo.fs_output.fs_r_buf[i] = NULL;
    m_rAIAWBInfo.fs_output.fs_g_buf[i] = NULL;
    m_rAIAWBInfo.fs_output.fs_b_buf[i] = NULL;
    m_rAIAWBInfo.fs_output.fs_y_buf[i] = NULL;
  }
#endif
  for (int idx = 0; idx < P1GGM_TBL_SIZE; idx++) {
    m_rP1GGMsetting.i4GGMtable[idx] =
    g_def_p1ggm_nvram.curve_param.enc_nvram_p1ggm[0][idx];
  }
  AI3A_LOG("[%d] config", m_sensor_idx);

  return MTRUE;
}

int32_t AisegMgr::LightWeightReConfig(
  const aiseg_mgr_config_t& ai3a_config_info) {
  m_i4tg_size_w = ai3a_config_info.tg_size_w;
  m_i4tg_size_h = ai3a_config_info.tg_size_h;

  m_ai3ao_crop.crop_rect_x = 0;
  m_ai3ao_crop.crop_rect_width = m_i4tg_size_w;
  m_ai3ao_crop.crop_rect_y = 0;
  m_ai3ao_crop.crop_rect_height = m_i4tg_size_h;

  AI3A_LOG("[%d][TG] w/h(%d/%d)",
    m_sensor_idx, m_i4tg_size_w, m_i4tg_size_h);

  return MTRUE;
}

int32_t AisegMgr::notifyAi3ao(int64_t request_id) {
  m_aiseg_listener->notifyai3aoBufDone(request_id);

  return MTRUE;
}

int32_t AisegMgr::isEnabled() {
  return aisa_thrd.enable;
}

int32_t AisegMgr::queryCap(int32_t iso) {
  int32_t enable_setting = 0;
  enable_setting =
    aisa_thrd.enable && ((iso > aisa_cap.runtime_iso_thr) ? 0 : 1);

  return enable_setting;
}

int32_t AisegMgr::DoCalculation(const aiseg_mgr_calc_t& aiseg_mgr_calc) {
  AI3A_LOG(
    "[%d][ai3ao] ai3ao_req_id(%#lx) ai3ao_buf(%p) fd(%d) segcache_hit(%d)"
    " motionpixel(%d) me_valid(%d) [info] master_idx(%d) iso(%d) "
    "exp(%" PRIu64 ") max_fps(%d) sensor_ori(%d) sensor_facing(%d) "
    "[aao] aao_winnum(%d/%d) "
    "rgbsum(%" PRIu64 "/%" PRIu64 "/%" PRIu64 "/%" PRIu64 ") "
    "[FOV crop][x/y/w/h] (%d/%d/%d/%d)",
    m_sensor_idx, aiseg_mgr_calc.ai3ao_info.ai3ao_req_id,
    aiseg_mgr_calc.ai3ao_info.ai3ao_buf, aiseg_mgr_calc.ai3ao_info.ai3ao_fd,
    aiseg_mgr_calc.segcache_hit, aiseg_mgr_calc.motionpixel,
    aiseg_mgr_calc.me_valid, aiseg_mgr_calc.master_idx, aiseg_mgr_calc.iso,
    aiseg_mgr_calc.exposure_time, aiseg_mgr_calc.max_fps,
    aiseg_mgr_calc.sensor_ori, aiseg_mgr_calc.sensor_facing,
    aiseg_mgr_calc.aao_windownum_x, aiseg_mgr_calc.aao_windownum_y,
    aiseg_mgr_calc.r_avg_sum, aiseg_mgr_calc.gr_avg_sum,
    aiseg_mgr_calc.gb_avg_sum, aiseg_mgr_calc.b_avg_sum,
    aiseg_mgr_calc.p1_crop.x, aiseg_mgr_calc.p1_crop.y,
    aiseg_mgr_calc.p1_crop.width, aiseg_mgr_calc.p1_crop.height);

  if (m_i4DbgCatEnable) {
    AI3A_LOG("[CAT][AWB] sensor_index:%d aiseg_segcache_hit:%d",
      m_sensor_idx, aiseg_mgr_calc.segcache_hit);
  }

  // previous setParam
  setMaxFPS(aiseg_mgr_calc.max_fps);

  // set sensor orientation and facing
  m_i4SensorRot = aiseg_mgr_calc.sensor_ori;
  m_i4SensorFacing = aiseg_mgr_calc.sensor_facing;

  // reset aithread run status
  aisa_thrd.run_status = 0;
  aiga_thrd.run_status = 0;
  aifs_thrd.run_status = 0;

  AIInfo_T rAIInfo = {0};
  rAIInfo.i4SensorIdx = aiseg_mgr_calc.sensor_idx;
  rAIInfo.i4MasterIdx = aiseg_mgr_calc.master_idx;
  rAIInfo.u4MagicNum =
    aiseg_mgr_calc.ai3ao_info.ai3ao_req_id & 0x00000000FFFFFFFF;
  rAIInfo.u4ISO = aiseg_mgr_calc.iso;

  setExposureTime(aiseg_mgr_calc.exposure_time);

  // map_sp for map output buffer
  rAIInfo.map_sp = std::move(aiseg_mgr_calc.map_sp);

  if (m_i4ptr_log)
    MY_LOGD("[%d] start DoCalculateion - ptr_object(%p) use_count(%ld)",
      m_sensor_idx, rAIInfo.map_sp.get(), rAIInfo.map_sp.use_count());

  // db param
  rAIInfo.db_param = m_Featurebuff;

  // set cache info
  rAIInfo.r_avg_sum = aiseg_mgr_calc.r_avg_sum;
  rAIInfo.gr_avg_sum = aiseg_mgr_calc.gr_avg_sum;
  rAIInfo.gb_avg_sum = aiseg_mgr_calc.gb_avg_sum;
  rAIInfo.b_avg_sum = aiseg_mgr_calc.b_avg_sum;
  rAIInfo.segcache_hit = aiseg_mgr_calc.segcache_hit;
  rAIInfo.motionpixel = aiseg_mgr_calc.motionpixel;
  rAIInfo.me_valid = aiseg_mgr_calc.me_valid;
  m_cache_hit = aiseg_mgr_calc.segcache_hit;

  // me info
#if ME_ENABLE
  if (!is_wait_finish_notified) {
    MEResult me_cli_result = {};
    me_cli_result = m_sp_me_cli->acquire();

    m_me_result.is_valid = me_cli_result.valid;
    if (m_me_result.valid) {
      m_me_result.mag_num = me_cli_result.frameNo;
      m_me_result.time_stamp = me_cli_result.timestamp;
      {  // Assign buffer info
        auto func = [](aiseg_me_buf_info_t& left, IImageBuffer* right) -> void {
          left.p_buf = reinterpret_cast<void*>(right->getBufVA(0));
          left.fd = right->getFD();
          left.buf_size = right->getBufSizeInBytes(0);
          left.buf_strides = right->getBufStridesInPixel(0);
          left.data_width = right->getImgSize().w;
          left.data_height = right->getImgSize().h;
          return;
        };
        func(m_me_result.Reserved_1, me_cli_result.Reserved_1);
        func(m_me_result.Reserved_2, me_cli_result.Reserved_2);
        func(m_me_result.Reserved_3, me_cli_result.Reserved_3);
        func(m_me_result.Reserved_4, me_cli_result.Reserved_4);
        func(m_me_result.Reserved_5, me_cli_result.Reserved_5);
      }
    }
  } else {
    MECli::unregisterME(m_sp_me_cli);
    m_sp_me_cli = NULL;
    is_wait_finish_notified = MFALSE;
  }
#endif
  rAIInfo.me_result = reinterpret_cast<void*>(&m_me_result);
#if 0
  // Determine AI feature FPS by APU query (cap or pv)
  if (aiga_thrd.state == AI3A_STATE_READY) {
    AISEG_TRACE_D("AIGA_getQueueLen");
    m_i4queueLen = ThreadAISEG::getInstance(m_pThreadAI3A_E2E)
                   ->getQueueLen(AI3A_THREAD_E2E, m_pAimember);
    AISEG_TRACE_END_D;
  } else if (aisa_thrd.state == AI3A_STATE_READY) {
    AISEG_TRACE_D("AISA_getQueueLen");
    m_i4queueLen = ThreadAISEG::getInstance(m_pThreadAI3A_Seg)
                   ->getQueueLen(AI3A_THREAD_SEG, m_pParam);
    AISEG_TRACE_END_D;
  } else if (aiga_thrd.state == AI3A_STATE_READY) {
    AISEG_TRACE_D("AIFS_getQueueLen");
    m_i4queueLen = ThreadAISEG::getInstance(m_pThreadAI3A_FS)
                   ->getQueueLen(AI3A_THREAD_FS, m_pAifsmember);
    AISEG_TRACE_END_D;
  }
  MY_LOGD("[%d] m_i4queueLen(%d)",
      m_sensor_idx, m_i4queueLen);
#endif
  // AISA
  rAIInfo.ai3ao_id = aiseg_mgr_calc.ai3ao_info.ai3ao_req_id;
  rAIInfo.vpubuff_info.crzo_fd = aiseg_mgr_calc.ai3ao_info.ai3ao_fd;
  rAIInfo.i4windownum_x = aiseg_mgr_calc.aao_windownum_x;
  rAIInfo.i4windownum_y = aiseg_mgr_calc.aao_windownum_y;

  rAIInfo.rCRZCfg.x = aiseg_mgr_calc.ai3ao_size.x;
  rAIInfo.rCRZCfg.y = aiseg_mgr_calc.ai3ao_size.y;

  rAIInfo.rCRZCfg.width = m_i4ai3ao_size_w = aiseg_mgr_calc.ai3ao_size.width;
  rAIInfo.rCRZCfg.height = m_i4ai3ao_size_h = aiseg_mgr_calc.ai3ao_size.height;

  rAIInfo.tg_size_w = m_i4tg_size_w;
  rAIInfo.tg_size_h = m_i4tg_size_h;

  // ai3ao crop setting
  rAIInfo.ai3ao_crop = aiseg_mgr_calc.ai3ao_crop;

  // p1/p2 crop setting
  rAIInfo.p1_crop = aiseg_mgr_calc.p1_crop;
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    rAIInfo.map_buf[i].semantic_buf =
      std::move(aiseg_mgr_calc.map_buf[i].semantic_buf);
    rAIInfo.map_buf[i].cv_offset = aiseg_mgr_calc.map_buf[i].cv_offset;
    rAIInfo.map_buf[i].label_offset = aiseg_mgr_calc.map_buf[i].label_offset;
    rAIInfo.map_buf[i].crop = aiseg_mgr_calc.map_buf[i].crop;
    rAIInfo.map_buf[i].map_width = aiseg_mgr_calc.map_buf[i].map_width;
    rAIInfo.map_buf[i].map_height = aiseg_mgr_calc.map_buf[i].map_height;

    if (rAIInfo.map_buf[i].semantic_buf != NULL) {
      AI3A_LOG_IF(m_i4DgbLog, "[%d] map_buf[%d] ptr_use_cnt(%ld)",
      m_sensor_idx, i, rAIInfo.map_buf[i].semantic_buf.use_count());
    }

    AI3A_LOG_IF(m_i4DgbLog,
      "[%d] map_buf[%d] map_size(%d/%d) crop(%d/%d/%d/%d)",
      m_sensor_idx, i,
      rAIInfo.map_buf[i].map_width, rAIInfo.map_buf[i].map_height,
      rAIInfo.map_buf[i].crop.x, rAIInfo.map_buf[i].crop.y,
      rAIInfo.map_buf[i].crop.width, rAIInfo.map_buf[i].crop.height);
  }

  // aisa preview current (target) fps
  rAIInfo.fps = aisa_thrd.pv_fps;

  // aiseg output num
  rAIInfo.p1_map_num = m_p1_map_num;
  rAIInfo.p2_map_num = m_p2_map_num;

  // FD info
  rAIInfo.fd_enable = m_fd_enable;
  rAIInfo.fd_area_cnt = m_fd_area_cnt;
  memcpy(&rAIInfo.fd_area, &fd_area, sizeof(aiseg_fd_area_t)*m_fd_area_cnt);
  rAIInfo.genderNum = m_genderNum;
  rAIInfo.poseNum = m_poseNum;
  rAIInfo.landmarkNum = m_landmarkNum;

  // AISEG_TRACE_D("setYUVInfo");
  setYUVInfo(reinterpret_cast<unsigned char*>
    (aiseg_mgr_calc.ai3ao_info.ai3ao_buf), rAIInfo);
  // AISEG_TRACE_END_D;

  if (m_i4ptr_log)
    MY_LOGD("[%d] end of DoCalculation -  ptr_object(%p) use_count(%ld)",
      m_sensor_idx, rAIInfo.map_sp.get(), rAIInfo.map_sp.use_count());

  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    if (aiseg_mgr_calc.map_buf[i].semantic_buf != NULL)
      AI3A_LOG_IF(m_i4DgbLog, "[%d] end of DoCalcuation - "
        "map_buf[%d] ptr_use_cnt(%ld)",
        m_sensor_idx, i, aiseg_mgr_calc.map_buf[i].semantic_buf.use_count());
  }

  return m_is_skip;
}

int32_t AisegMgr::ManualSetOrientation(const int32_t enable,
                                           const int32_t orientation) {
  m_i4ManualOrientationEnable = enable;
  m_i4ManualOrientation = orientation;
  AI3A_LOG_LV(AI3A_LOG_LV0, " enable:%d, orientation:%d\n",
             m_i4ManualOrientationEnable, m_i4ManualOrientation);
  return MTRUE;
}

int32_t AisegMgr::ManualSetAIAWB(const int32_t manual, const int32_t enable) {
  m_i4ManualAIAWB = manual;
  aiga_thrd.runtime_enable = enable;
  aisa_thrd.runtime_enable = enable;
  AI3A_LOG_LV(AI3A_LOG_LV0, " manual:%d, enable:%d\n",
             manual, enable);
  return MTRUE;
}

MBOOL AisegMgr::dumpBuf(char* fileName,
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
    AI3A_LOG("dump %s return: %d", fileName, ret);

    if (ret == MFALSE)
      AI3A_LOG("fwrite err = %d", ret);
    ret = fclose(fp);
    if (ret == 0)
      return MTRUE;
    else
      return MFALSE;
  }
}

MBOOL AisegMgr::dumpAISA(char* fileName,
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
    if (ret == 0)
      return MTRUE;
    else
      return MFALSE;
  }
}

MBOOL AisegMgr::setP1GGMInfo(const p1ggm_input_t& rP1GGM_AEinfo) {
  if ((aisa_thrd.enable) || (aifs_thrd.enable)) {
    AI3A_LOG_IF(m_i4DgbLog,
      "[%d][P1GGM_AEinfo] lv(%d) ae_stable(%d) m_pP1ggmParam(%p)\n",
      m_sensor_idx,
      rP1GGM_AEinfo.lv, rP1GGM_AEinfo.ae_stable, m_pP1ggmParam);
  } else {
    AI3A_LOG(
      "[%d] P1GGM disable due to AISEG_Enable(%d)",
     m_sensor_idx, aisa_thrd.enable);
    return MTRUE;
  }

  p1ggm_runtime_info_t runtime_info = {};
  p1ggm_output_t pp1ggm_out = {};

  runtime_info.ae_stable = rP1GGM_AEinfo.ae_stable;
  memcpy(runtime_info.histogram, rP1GGM_AEinfo.histogram,
         sizeof(MUINT32) * P1GGM_HIST_BIN);
  runtime_info.lv = rP1GGM_AEinfo.lv;

  runtime_info.ev_delta_index = 0;
  runtime_info.ev_ratio = 0;
  runtime_info.flare_offset = 0;
  runtime_info.backlight_prob = 0;
  runtime_info.night_prob = 0;

#if 0
  for (MINT i = 0; i < P1GGM_HIST_BIN ; i++)
    AI3A_LOG_IF(m_i4DgbLog, "[%s()] runtime_info.histogram[%d]=%d ",
    __FUNCTION__, i,  runtime_info.histogram[i]);
#endif

  if (m_pP1ggmParam != MNULL) {
    if (m_i4AAAtraceEnable)
      AISEG_TRACE_D("p1ggm_run");
    AISEG::p1ggm_run(runtime_info, m_pP1ggmParam, &pp1ggm_out);

    if (m_i4AAAtraceEnable)
      AISEG_TRACE_END_D;

    memcpy(m_rP1GGMsetting.i4GGMtable, pp1ggm_out.lut,
           sizeof(int) * P1GGM_TBL_SIZE);
#if 0
        for (MINT i = 0; i < P1GGM_TBL_SIZE ; i++)
            AI3A_LOG_LV(AI3A_LOG_LV0, "[%s()] pp1ggm_out->lut[%d] = %d,"
            "i4GGMtable[%d]=%d ", __FUNCTION__, i, pp1ggm_out->lut[i], i,
            m_rP1GGMsetting.i4GGMtable[i]);
#else
    AI3A_LOG_IF(m_i4DgbLog,
      "[%d][histogram] 64/128(%d/%d) [pp1ggm_out.lut] 64/128(%d/%d)"
      "[GGMtable] 64]/128(%d/%d)",
      m_sensor_idx,
      runtime_info.histogram[64], runtime_info.histogram[128],
      pp1ggm_out.lut[64], pp1ggm_out.lut[128],
      m_rP1GGMsetting.i4GGMtable[64], m_rP1GGMsetting.i4GGMtable[128]);
#endif
  } else {
    AI3A_LOG("[%d] m_pP1ggmParam is NULL", m_sensor_idx);
  }
  return MTRUE;
}

int32_t AisegMgr::isFrameSkip(const aiseg_mgr_calc_t& aiseg_mgr_calc) {
  int32_t ret = MFALSE;
  AIInfo_T rAIInfo = {};

  aisa_thrd.run_status = 2;

  rAIInfo.i4SensorIdx = aiseg_mgr_calc.sensor_idx;
  rAIInfo.i4MasterIdx = aiseg_mgr_calc.master_idx;
  rAIInfo.u4MagicNum =
    aiseg_mgr_calc.ai3ao_info.ai3ao_req_id & 0x00000000FFFFFFFF;
  rAIInfo.u4ISO = aiseg_mgr_calc.iso;

  // set cache info
#if 0
  rAIInfo.r_avg_sum = aiseg_mgr_calc.r_avg_sum;
  rAIInfo.gr_avg_sum = aiseg_mgr_calc.gr_avg_sum;
  rAIInfo.gb_avg_sum = aiseg_mgr_calc.gb_avg_sum;
  rAIInfo.b_avg_sum = aiseg_mgr_calc.b_avg_sum;
  rAIInfo.segcache_hit = aiseg_mgr_calc.segcache_hit;
  rAIInfo.motionpixel = aiseg_mgr_calc.motionpixel;
  rAIInfo.me_valid = aiseg_mgr_calc.me_valid;
#endif
  m_cache_hit = aiseg_mgr_calc.segcache_hit;

  // me info
#if ME_ENABLE
  if (!is_wait_finish_notified) {
    MEResult me_cli_result = {};
    me_cli_result = m_sp_me_cli->acquire();

    m_me_result.is_valid = me_cli_result.valid;
    if (m_me_result.valid) {
      m_me_result.mag_num = me_cli_result.frameNo;
      m_me_result.time_stamp = me_cli_result.timestamp;
      {  // Assign buffer info
        auto func = [](aiseg_me_buf_info_t& left, IImageBuffer* right) -> void {
        left.p_buf = reinterpret_cast<void*>(right->getBufVA(0));
        left.fd = right->getFD();
        left.buf_size = right->getBufSizeInBytes(0);
        left.buf_strides = right->getBufStridesInPixel(0);
        left.data_width = right->getImgSize().w;
        left.data_height = right->getImgSize().h;
        return;
        };
        func(m_me_result.Reserved_1, me_cli_result.Reserved_1);
        func(m_me_result.Reserved_2, me_cli_result.Reserved_2);
        func(m_me_result.Reserved_3, me_cli_result.Reserved_3);
        func(m_me_result.Reserved_4, me_cli_result.Reserved_4);
        func(m_me_result.Reserved_5, me_cli_result.Reserved_5);
      }
    }
  } else {
    MECli::unregisterME(m_sp_me_cli);
    m_sp_me_cli = NULL;
    is_wait_finish_notified = MFALSE;
  }
  rAIInfo.me_result = reinterpret_cast<void*>(&m_me_result);
#endif

  rAIInfo.ai3ao_id = aiseg_mgr_calc.ai3ao_info.ai3ao_req_id;

  if (m_i4DbgCatEnable) {
    AI3A_LOG("[CAT][AWB] sensor_index:%d dropframe:%d",
      m_sensor_idx, aisa_thrd.dropframe);
  }

  AI3A_LOG(
    "[%d] magicNum (%" PRIu64 ") ai3ao_req_id(%#lx) "
    "m_i4SkipFrame_SA(%d) m_i4MasterIdx(%d) "
    "AISA_state(%d) lib_status(0x%x)\n",
    rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum, rAIInfo.ai3ao_id,
    aisa_thrd.skipframe, rAIInfo.i4MasterIdx,
    aisa_thrd.state, m_lib_status);

  AI3AO_used(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

  if (aisa_thrd.state == AI3A_STATE_INIT_FAIL) {
    AI3A_LOG(
      "[%d] crzo callback (magicNum %" PRIu64 ") - AISA init fail!\n",
      m_sensor_idx, rAIInfo.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

    ret = MTRUE;
  } else if (aisa_thrd.state == AI3A_STATE_WAIT_UNINIT) {
    AI3A_LOG(
      "[%d] crzo callback (magicNum %" PRIu64 ") - AISA wait uninit!\n",
      m_sensor_idx, rAIInfo.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

    ret = MTRUE;
  } else if (aisa_thrd.state == AI3A_STATE_UNINIT) {
    AI3A_LOG(
      "[%d] crzo callback (magicNum %" PRIu64 ") - AISA uninit!\n",
      m_sensor_idx, rAIInfo.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

    ret = MTRUE;
  } else if ((aisa_thrd.state == AI3A_STATE_RUN) ||
             (aisa_thrd.state == AI3A_STATE_PROCESS)) {
    aisa_thrd.dropframe = aisa_thrd.dropframe + 1;
    AI3A_LOG(
      "[drop][%d] DropFrame(%d) skipframe(%d) MagicNum(%" PRIu64 ") "
      "p_param(%p) "
      "orientation(%d) - crzo callback (magicNum %" PRIu64 ")\n",
      rAIInfo.i4SensorIdx,
      aisa_thrd.dropframe, aisa_thrd.skipframe, rAIInfo.u4MagicNum,
      rAIInfo.p_param, rAIInfo.i4Orientation,
      rAIInfo.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);
    ret = MTRUE;
  }

  if ((!aisa_thrd.enable) || aisa_thrd.adb_disable) {
    AI3A_LOG_IF(m_i4DgbLog,
      "crzo callback (magicNum %" PRIu64 ") - AISA disable\n",
      rAIInfo.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

    ret = MTRUE;
  }

  // check algo init status
  if (aisa_thrd.slave_fps > 0) {
    std::lock_guard<std::mutex> autoLock(algo_init);
    if ((aisa_thrd.state == AI3A_STATE_READYTOINIT) ||
         (aisa_thrd.state == AI3A_STATE_INIT)) {
      if (m_algo_init_done != 0) {
        aisa_thrd.skipframe = 1;
        AI3A_LOG(
          "[%d] need to skip: m_algo_init_done(%d)\n",
          rAIInfo.i4SensorIdx, m_algo_init_done);
        AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);
        return MTRUE;
      } else {
        aisa_thrd.skipframe = 0;
        m_algo_init_done = 1;
        AI3A_LOG(
          "[%d] can do init: m_algo_init_done(%d)\n",
          rAIInfo.i4SensorIdx, m_algo_init_done);
      }
    }
  }

  if ((!aisa_thrd.slave_fps) && (rAIInfo.i4SensorIdx != rAIInfo.i4MasterIdx)) {
    AI3A_LOG_IF(m_i4DgbLog,
      "[%d] crzo callback (magicNum %" PRIu64 ") - AISA skip ! "
      "slave_fps(%d) i4SensorIdx = %d, m_i4MasterIdx = %d \n",
      rAIInfo.i4SensorIdx,
      rAIInfo.u4MagicNum, aisa_thrd.slave_fps, rAIInfo.i4SensorIdx,
      rAIInfo.i4MasterIdx);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

    ret = MTRUE;
  } else if (aisa_thrd.skipframe > 0) {
    // check if runtime disable or not
    if (!m_i4ManualAIAWB) {
      getAi3aRuntimeEnable(aisa_thrd, rAIInfo);
    }

    if (aisa_thrd.runtime_enable != m_rAIAWBInfo.i4SAenable) {
      aisa_thrd.skipframe = 0;
      AI3A_LOG("[%d](magicNum %" PRIu64 ") runtimeEnable(%d) -> (%d)"
        "m_i4MasterIdx = %d, SkipFrame_SA = %d\n",
      rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum,
      m_rAIAWBInfo.i4SAenable, aisa_thrd.runtime_enable,
      rAIInfo.i4MasterIdx, aisa_thrd.skipframe);
      m_rAIAWBInfo.i4SAenable = aisa_thrd.runtime_enable;
    } else if ((aisa_thrd.cache_status == 1) && (m_cache_hit == 0)) {
      aisa_thrd.skipframe = 0;
      AI3A_LOG("[%d](magicNum %" PRIu64 ") cache_hit(1) -> (0)"
        "m_i4MasterIdx = %d, SkipFrame_SA = %d\n",
        rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum,
        rAIInfo.i4MasterIdx, aisa_thrd.skipframe);
    } else {
      aisa_thrd.skipframe--;
      AI3A_LOG_IF(m_i4DgbLog,
        "[%d] crzo callback (magicNum %" PRIu64 ") Skip frame :"
        "m_i4MasterIdx = %d, SkipFrame_SA = %d\n",
        rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.i4MasterIdx,
        aisa_thrd.skipframe);
      AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

      ret = MTRUE;
    }
  } else if ((rAIInfo.u4MagicNum & 0xFFFFFFFF) == 0xFFFFFFFF) {
    // dummy frame : skip calculation
    AI3A_LOG_IF(m_i4DgbLog,
      "[%d] crzo callback (magicNum %" PRIu64 ") - no request\n",
      rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

    ret = MTRUE;
  }

  return ret;
}

MBOOL AisegMgr::setYUVInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo) {
  MINT32 SrcSize = 0;
  m_is_skip = 1;

  m_rAIInfo.map_sp = NULL;
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      m_rAIInfo.map_buf[i].semantic_buf = NULL;
  }

  SrcSize = m_i4ai3ao_size_w * m_i4ai3ao_size_h * 2;

  if (m_i4ptr_log) {
    MY_LOGD("[%d] start setYUVInfo - ptr_object(%p) use_count(%ld)",
      m_sensor_idx, rAIInfo.map_sp.get(),
      rAIInfo.map_sp.use_count());

    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      if (rAIInfo.map_buf[i].semantic_buf != NULL)
        AI3A_LOG("[%d] start setYUVInfo - "
        "map_buf[%d]: buf(%#" PRIxPTR ") ptr_use_cnt(%ld)",
        m_sensor_idx, i, rAIInfo.map_buf[i].semantic_buf->getBufVA(0),
        rAIInfo.map_buf[i].semantic_buf.use_count());
    }
  }

  AI3A_LOG(
    "[%d] ai3ao_req_id(%#lx) m_i4SkipFrame_SA(%d) m_i4MasterIdx(%d) "
    "AISA_state(%d) SrcSize(%d), ImgSize(%d) lib_status(0x%x)\n",
    rAIInfo.i4SensorIdx, rAIInfo.ai3ao_id,
    aisa_thrd.skipframe, rAIInfo.i4MasterIdx,
    aisa_thrd.state, SrcSize, m_i4ai3ao_size_w * m_i4ai3ao_size_h * 2,
    m_lib_status);

  // dump CRZO
  if (m_i4DumpCrzoEnable) {
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];
    MINT32 ret = 0;

    strncpy(folderName, "/data/vendor/camera_dump/crzo", FILE_NAME_SIZE);
    ret = snprintf(fileName, sizeof(fileName),
      "/data/vendor/camera_dump/crzo/crzo_%d_%d.raw", m_dump_count,
      (int32_t)rAIInfo.u4MagicNum);
    if (ret >= 0) {
      if (dumpBuf(fileName, folderName, reinterpret_cast<void*>(yuvBuf),
                  SrcSize)) {
        AI3A_LOG("[dump crzo] %s\n", fileName);
      }
    }
  }

  // calculte orientation
  if (!m_i4ManualOrientationEnable) {
    calculateRotateDegree(mpSensorProvider, m_i4orientation);
    rAIInfo.i4Orientation = m_i4orientation;
  } else {
    rAIInfo.i4Orientation = m_i4ManualOrientation;
  }

  rAIInfo.p_param = m_pParam;
  rAIInfo.p_aifs_member = m_pAifsmember;
  m_yuvBuf = yuvBuf;

  if (m_i4ptr_log) {
    MY_LOGD("[%d] In setYUVInfo - ptr_object(%p) use_count(%ld)",
      m_sensor_idx, rAIInfo.map_sp.get(),
      rAIInfo.map_sp.use_count());
  }

  std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);

  if ((aisa_thrd.state == AI3A_STATE_READYTOINIT) ||
      (aisa_thrd.state == AI3A_STATE_INIT)) {
    rAIInfo.eSaState = AI3A_STATE_INIT;
    rAIInfo.lib_status = &m_lib_status;

    AI3A_LOG(
     "[AI3A_STATE_INIT][%d] MagicNum(%" PRIu64 ") p_param(%p) "
     "m_pAifsmember(%p)"
     " orientation(%d) - crzo callback (magicNum %" PRIu64 ")\n",
     rAIInfo.i4SensorIdx,
     rAIInfo.u4MagicNum, rAIInfo.p_param,
     rAIInfo.p_aifs_member,
     rAIInfo.i4Orientation, rAIInfo.u4MagicNum);

    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

    m_rAIAWBInfo.i4SAenable = aisa_thrd.runtime_enable;
    rAIInfo.i4SA_model = aisa_thrd.modelname;
    aisa_thrd.run_status = 1;

    m_pThreadAI3A_Seg = ThreadAISEG::createInstance(
        m_yuvBuf, AI3A_THREAD_SEG, rAIInfo);
    ThreadAISEG::getInstance(m_pThreadAI3A_Seg)
        ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, rAIInfo);

    rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_PROCESS;
    aisa_thrd.dropframe = 0;
  } else if (aisa_thrd.state == AI3A_STATE_READY) {
    // check cache
    if (m_cache_hit != aisa_thrd.cache_status) {
      aisa_thrd.cache_status = m_cache_hit;
      aisa_thrd.queue_len = -1;
      if (aisa_thrd.cache_status == 1) {
        aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, m_cache_fps);
      }
    }

    // change fps when capture
    if (((aisa_thrd.cache_status != 1) &&
        (aisa_thrd.queue_len != m_i4queueLen)) ||
        (rAIInfo.i4MasterIdx != m_i4MasterIdx)) {
      aisa_thrd.queue_len = m_i4queueLen;
      m_i4MasterIdx = rAIInfo.i4MasterIdx;
      if (m_i4queueLen == 0) {
        // capture
        aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aisa_thrd.cap_fps);
        AI3A_LOG(
          "[%d][In capture - change fps] SkipFrame = %d  \n",
          m_sensor_idx, aisa_thrd.skipframe_ref);
      } else {
        aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS,
          (rAIInfo.i4SensorIdx == rAIInfo.i4MasterIdx) ?
           (aisa_thrd.pv_fps) : (aisa_thrd.slave_fps));
        AI3A_LOG(
          "[%d][In preview - change fps] SkipFrame = %d  \n",
          m_sensor_idx, aisa_thrd.skipframe_ref);
      }
    }

    AI3A_LOG_IF(m_i4DgbLog,
      "[%d] QueueLen(%d) cache_status(%d) skipframe_ref(%d)",
      m_sensor_idx, m_i4queueLen, aisa_thrd.cache_status,
      aisa_thrd.skipframe_ref);

      aisa_thrd.skipframe = aisa_thrd.skipframe_ref;

    // check if runtime disable or not
    if (!m_i4ManualAIAWB) {
      getAi3aRuntimeEnable(aisa_thrd, rAIInfo);
    }
    m_rAIAWBInfo.i4SAenable = aisa_thrd.runtime_enable;

    if ((aisa_thrd.runtime_enable == 0) || (aisa_thrd.skipframe_ref == -1)) {
      AI3A_LOG_IF(m_i4DgbLog,
        "[AI3A_STATE_READY][%d] Runtime disable - MagicNum(%" PRIu64 ") "
        "p_param(%p) orientation(%d) m_i4SA_bufIndex (%d) "
        "p_sa_buf(%p) - crzo callback (magicNum %" PRIu64 ")\n",
        rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_param,
        rAIInfo.i4Orientation, m_i4SA_bufIndex, rAIInfo.p_sa_buf,
        rAIInfo.u4MagicNum);
      AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);

      rAIInfo.map_sp = NULL;
      m_rAIInfo.map_sp = NULL;
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        rAIInfo.map_buf[i].semantic_buf = NULL;
        m_rAIInfo.map_buf[i].semantic_buf = NULL;
      }

      return MTRUE;
    }

    if (yuvBuf == NULL) {
      AI3A_LOG(
        "[AI3A_STATE_READY][%d] crzobuff is NULL - MagicNum(%" PRIu64 ") "
        "p_param(%p) orientation(%d) m_i4SA_bufIndex(%d) "
        "p_sa_buf(%p) - crzo callback (magicNum %" PRIu64 ")\n",
        rAIInfo.i4SensorIdx, rAIInfo.u4MagicNum, rAIInfo.p_param,
        rAIInfo.i4Orientation, m_i4SA_bufIndex, rAIInfo.p_sa_buf,
        rAIInfo.u4MagicNum);
      AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);
      rAIInfo.map_sp = NULL;
      m_rAIInfo.map_sp = NULL;
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        rAIInfo.map_buf[i].semantic_buf = NULL;
        m_rAIInfo.map_buf[i].semantic_buf = NULL;
      }
      return MTRUE;
    }

     // map buf
    rAIInfo.p_sa_buf = rAIInfo.map_sp->semantic_map;
    rAIInfo.p_sa_buf2 = rAIInfo.map_sp->person_map;

    if ((rAIInfo.p_param == NULL) || (rAIInfo.p_sa_buf == NULL) ||
        (rAIInfo.p_sa_buf2 == NULL)) {
      AI3A_LOG(
        "[AI3A_STATE_READY][%d] p_param/sa_buf is NULL - "
        "MagicNum(%" PRIu64 ") "
        "p_param(%p) orientation(%d) m_i4SA_bufIndex(%d) "
        "p_sa_buf(%p) p_sa_buf2(%p) "
        "-crzo callback (magicNum %" PRIu64 ")\n",
        rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_param,
        rAIInfo.i4Orientation, m_i4SA_bufIndex,
        rAIInfo.p_sa_buf, rAIInfo.p_sa_buf2, rAIInfo.u4MagicNum);
      AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);
      rAIInfo.map_sp = NULL;
      m_rAIInfo.map_sp = NULL;
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        rAIInfo.map_buf[i].semantic_buf = NULL;
        m_rAIInfo.map_buf[i].semantic_buf = NULL;
      }

      return MTRUE;
    }

    // check output buffer
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      if ((rAIInfo.map_buf[i].enable == 1) &&
          (rAIInfo.map_buf[i].semantic_buf == NULL)) {
        AI3A_LOG(
          "[AI3A_STATE_READY][%d] output buffer is NULL - "
          "MagicNum(%" PRIu64 ") "
          "p_param(%p) orientation(%d) m_i4SA_bufIndex(%d) "
          "p_sa_buf(%p) - crzo callback (magicNum %" PRIu64 ")\n",
          rAIInfo.i4SensorIdx,
          rAIInfo.u4MagicNum, rAIInfo.p_param,
          rAIInfo.i4Orientation, m_i4SA_bufIndex,
          rAIInfo.p_sa_buf, rAIInfo.u4MagicNum);
        AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);
        m_rAIInfo.map_sp = NULL;
        rAIInfo.map_sp = NULL;

        return MTRUE;
      }
    }

    rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_RUN;
    {
      std::lock_guard<std::mutex> autoLock(m_AI3A_Mtx);
      m_rAIInfo.map_sp = NULL;
      m_rAIInfo = rAIInfo;
    }

    // ndd buf
    if (m_ndd_enable) {
      rAIInfo.semantic_ndd.buf = m_AISA_OutBuf[m_i4SA_bufIndex];
      rAIInfo.semantic_ndd.buf_size = m_semantic_ndd.buf_size;
      rAIInfo.semantic_ndd.max_size = m_semantic_ndd.max_size;
      rAIInfo.person_ndd.buf = m_AISA_OutBuf_2[m_i4SA_bufIndex];
      rAIInfo.person_ndd.buf_size = m_person_ndd.buf_size;
      rAIInfo.person_ndd.max_size = m_person_ndd.max_size;
      // p2
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        rAIInfo.map_ndd[i].buf = m_ndd_OutBuf[i][m_i4SA_bufIndex];
        rAIInfo.map_ndd[i].buf_size = m_map_ndd[i].buf_size;
        rAIInfo.map_ndd[i].max_size = m_map_ndd[i].max_size;
      }
      m_i4SA_bufIndex = (m_i4SA_bufIndex + 1) % AIOUTPUT_BUF_NUM;
    } else {
      rAIInfo.semantic_ndd.buf = NULL;
      rAIInfo.semantic_ndd.buf_size = 0;
      rAIInfo.semantic_ndd.max_size = 0;
      rAIInfo.person_ndd.buf = NULL;
      rAIInfo.person_ndd.buf_size = 0;
      rAIInfo.person_ndd.max_size = 0;
      // p2
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        rAIInfo.map_ndd[i].buf = NULL;
        rAIInfo.map_ndd[i].buf_size = 0;
        rAIInfo.map_ndd[i].max_size = 0;
      }
    }

    rAIInfo.i4DumpdbgEnable = m_i4DumpdbgEnable;
    rAIInfo.vpubuff_info.crzobuff = yuvBuf;
    rAIInfo.vpubuff_info.pp_fd = vpubuff_info.pp_fd;
    rAIInfo.vpubuff_info.ppbuff = (unsigned char*)vpubuff_info.ppbuff;
    rAIInfo.vpubuff_info.ion_drv_handle = vpubuff_info.ion_drv_handle;
    aisa_thrd.run_status = 1;
    m_is_skip = 0;

    AI3A_LOG_IF(m_i4DgbLog,
      "[AI3A_STATE_READY][%d] MagicNum(%" PRIu64 ") p_param(%p) "
      "orientation(%d) m_i4SA_bufIndex(%d) semantic_ndd(%p) person_ndd(%p) "
      "sa_buf(%p) sa_buf2(%p)"
      "[vpubuf info] crzo_df(%d) "
      "crzobuff(%p) pp_fd(%d) ppbuff(%p) handle(%d)\n",
      rAIInfo.i4SensorIdx,
      rAIInfo.u4MagicNum, rAIInfo.p_param,
      rAIInfo.i4Orientation, m_i4SA_bufIndex,
      rAIInfo.semantic_ndd.buf, rAIInfo.person_ndd.buf,
      rAIInfo.p_sa_buf, rAIInfo.p_sa_buf2,
      rAIInfo.vpubuff_info.crzo_fd,
      rAIInfo.vpubuff_info.crzobuff,
      rAIInfo.vpubuff_info.pp_fd,
      rAIInfo.vpubuff_info.ppbuff,
      rAIInfo.vpubuff_info.ion_drv_handle);

    ThreadAISEG::getInstance(m_pThreadAI3A_Seg)
        ->postCmd(yuvBuf, AI3A_THREAD_SEG, rAIInfo);

    aisa_thrd.dropframe = 0;
  } else if ((aisa_thrd.state == AI3A_STATE_RUN) ||
             (aisa_thrd.state == AI3A_STATE_PROCESS)) {
    aisa_thrd.dropframe = aisa_thrd.dropframe + 1;
    AI3A_LOG(
        "[drop][%d] DropFrame(%d) MagicNum(%" PRIu64 ") p_param(%p) "
        "orientation(%d) - crzo callback (magicNum %" PRIu64 ")\n",
        rAIInfo.i4SensorIdx,
        aisa_thrd.dropframe, rAIInfo.u4MagicNum,
        rAIInfo.p_param, rAIInfo.i4Orientation,
        rAIInfo.u4MagicNum);
    AI3AO_release(AI3A_THREAD_SEG, rAIInfo.ai3ao_id);
  }

  if (m_i4ptr_log) {
    MY_LOGD("[%d] end of setYUVInfo - ptr_object(%p) use_count(%ld)",
      m_sensor_idx, rAIInfo.map_sp.get(),
      rAIInfo.map_sp.use_count());

    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      if (rAIInfo.map_buf[i].semantic_buf != NULL)
        AI3A_LOG("[%d] end of setYUVInfo - "
        "map_buf[%d] ptr_use_cnt(%ld)",
        m_sensor_idx, i, rAIInfo.map_buf[i].semantic_buf.use_count());
    }
  }

  rAIInfo.map_sp = NULL;
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    rAIInfo.map_buf[i].semantic_buf = NULL;
    m_rAIInfo.map_buf[i].semantic_buf = NULL;
  }

  return MTRUE;
}

MBOOL AisegMgr::setAAOInfo(unsigned char* aaoBuf, AIInfo_T& rAIInfo) {
#if 0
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
    rAIInfo.i4GA_model = aiga_thrd.modelname;

    AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%s()][AI3A_STATE_INIT][%d] MagicNum = %d, p_aimember = %p \n",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        rAIInfo.u4MagicNum, rAIInfo.p_aimember);

    aiga_thrd.run_status = 1;
    m_pThreadAI3A_E2E = ThreadAI3A::createInstance(NULL, AI3A_THREAD_E2E,
                                                   rAIInfo);
    ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
        ->postCmd(NULL, AI3A_THREAD_E2E, rAIInfo);

    rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_PROCESS;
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
        ->postCmd(NULL, AI3A_THREAD_E2E, rAIInfo);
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
#endif
  return MTRUE;
}

MBOOL AisegMgr::setFSInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo) {
#if 0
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
    m_rAIInfo_Runtime.i4FS_model = aifs_thrd.modelname;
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
    m_pThreadAI3A_FS = ThreadAI3A::createInstance(
        m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo_Runtime);
    ThreadAI3A::getInstance(m_pThreadAI3A_FS)
        ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo_Runtime);

    m_rAIInfo_Runtime.eFsState = aifs_thrd.state = AI3A_STATE_PROCESS;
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
        ->postCmd(yuvBuf, AI3A_THREAD_FS, m_rAIInfo_Runtime);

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
#endif
  return MTRUE;
}

MBOOL AisegMgr::setAIAWBInfo(AI3A_Thread rAI3A_thread,
                            aiseg_info_t rAIAWBInfo,
                            AIInfo_T& rAIInfo,
                            void* p_ai) {
  MINT32 ret = 0;

  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      if (rAIAWBInfo.u4MagicNum_SA != 0) {
        AI3AO_release(AI3A_THREAD_SEG, m_rAIInfo.ai3ao_id);
        AI3A_LOG_IF(m_i4DgbLog,
          "[%d] crzo callback (magicNum %" PRIu64 ")\n",
          m_sensor_idx, rAIAWBInfo.u4MagicNum_SA);
      }

      {
        std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);

        if (m_test_mode && m_test_initfail) {
          AI3A_LOG("[%d] test init fail", m_sensor_idx);
          aisa_thrd.state = AI3A_STATE_INIT_FAIL;
          sem_post(&aisa_thrd.sem_stop);
        } else if (aisa_thrd.state == AI3A_STATE_WAIT_UNINIT) {
          m_rAIInfo.eSaState = aisa_thrd.state = AI3A_STATE_UNINIT;
          if (!aisa_thrd.adb_disable) {
            m_rAIInfo.p_param = m_pParam = p_ai;

            ThreadAISEG::getInstance(m_pThreadAI3A_Seg)
              ->postCmd(m_yuvBuf, AI3A_THREAD_SEG, m_rAIInfo);
          }
        } else if (aisa_thrd.state != AI3A_STATE_INIT) {
          std::lock_guard<std::mutex> autoLock(m_aiseg_output_mtx);

          m_rAIAWBInfo.i4SensorDev = rAIAWBInfo.i4SensorDev;
          m_rAIAWBInfo.u4MagicNum_SA = rAIAWBInfo.u4MagicNum_SA;
          m_rAIAWBInfo.i4OutputValid = rAIAWBInfo.i4OutputValid;
          m_i4queueLen = rAIAWBInfo.len;

          if (m_rAIAWBInfo.i4OutputValid == 1) {
            // check aiseg output
            bool check_result = MTRUE;
            if (!((rAIAWBInfo.p_sa_buf != NULL) &&
               (rAIAWBInfo.p_sa_buf2 != NULL) &&
               (rAIAWBInfo.semantic_class_ver > 0) &&
                (rAIAWBInfo.person_class_ver > 0))) {
              check_result = MFALSE;
              MY_LOGE("AISeg p1 output is incorrect! sa_buf(%p) sa_buf2(%p) "
                "class_ver(%d/%d)", rAIAWBInfo.p_sa_buf, rAIAWBInfo.p_sa_buf2,
                rAIAWBInfo.semantic_class_ver, rAIAWBInfo.person_class_ver);
              if (m_i4ptr_log) {
                CAM_ULOGM_ASSERT(false, "AISeg p1 output is incorrect!");
              }
            } else if (m_p2_map_num > 0) {
              int32_t valid_map_buf = 0;
              for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
                valid_map_buf = (rAIAWBInfo.map_buf[i].semantic_buf != NULL) ?
                                (valid_map_buf + 1) : valid_map_buf;
              }
              if (m_p2_map_num != valid_map_buf) {
                check_result = MFALSE;
                MY_LOGE("AISeg p2 out is incorrect! p2(%d != %d)",
                  m_p2_map_num, valid_map_buf);
                if (m_i4ptr_log) {
                  CAM_ULOGM_ASSERT(false, "AISeg p2 out is incorrect!");
                }
              }
            }

            if (check_result == MTRUE) {
              m_rAIAWBInfo.p_sa_buf = rAIAWBInfo.p_sa_buf;
              m_rAIAWBInfo.p_sa_buf2 = rAIAWBInfo.p_sa_buf2;
              m_rAIAWBInfo.map_sp = NULL;
              m_rAIAWBInfo.map_sp = std::move(rAIAWBInfo.map_sp);
              for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
                m_rAIAWBInfo.map_buf[i].semantic_buf = NULL;
              }

              // p2 map output
              for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
                m_rAIAWBInfo.map_buf[i].semantic_buf = NULL;
                m_rAIAWBInfo.map_buf[i] = rAIAWBInfo.map_buf[i];
                rAIAWBInfo.map_buf[i].semantic_buf = NULL;
                m_rAIAWBInfo.map_ndd[i] = rAIAWBInfo.map_ndd[i];
              }

              rAIAWBInfo.map_sp = NULL;
              for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
                rAIAWBInfo.map_buf[i].semantic_buf = NULL;
                if (m_rAIAWBInfo.map_buf[i].semantic_buf != NULL) {
                  AI3A_LOG_IF(m_i4ptr_log, "[%d] setAIAWBInfo - map_buf[%d]"
                  " ptr_use_cnt(%ld)",
                  m_sensor_idx, i,
                  m_rAIAWBInfo.map_buf[i].semantic_buf.use_count());
                }
              }

              if (m_i4ptr_log) {
                MY_LOGD("[%d] setAIAWBInfo - ptr_object(%p) use_count(%ld)",
                  m_sensor_idx, m_rAIAWBInfo.map_sp.get(),
                  m_rAIAWBInfo.map_sp.use_count());
              }

              m_rAIAWBInfo.semantic_ndd = rAIAWBInfo.semantic_ndd;
              m_rAIAWBInfo.semantic_class_ver = rAIAWBInfo.semantic_class_ver;
              m_rAIAWBInfo.person_ndd = rAIAWBInfo.person_ndd;
              m_rAIAWBInfo.person_class_ver = rAIAWBInfo.person_class_ver;
              m_rAIAWBInfo.i4sa_bufsize = m_i4SA_bufSize;
              m_rAIAWBInfo.i4sa_dumpsize = m_i4SA_bufSize;
              m_rAIAWBInfo.i4orientation = rAIAWBInfo.i4orientation;
              m_rAIAWBInfo.aao_magic_num = rAIAWBInfo.aao_magic_num;
              m_rAIAWBInfo.fd_num = rAIAWBInfo.fd_num;
              m_rAIAWBInfo.genderNum = rAIAWBInfo.genderNum;
              m_rAIAWBInfo.poseNum = rAIAWBInfo.poseNum;
              m_rAIAWBInfo.landmarkNum = rAIAWBInfo.landmarkNum;
              m_rAIAWBInfo.fs_count = rAIAWBInfo.fs_count;
              memset(&m_rAIAWBInfo.fd_area, 0,
                sizeof(aiseg_fd_area_t) * AISEG_MAX_FD_METER_AREAS);
              memset(&m_rAIAWBInfo.fs_info, 0,
                sizeof(aifs_fd_info_t) * AISEG_MAX_FD_METER_AREAS);
              memcpy(&m_rAIAWBInfo.fd_area, &rAIAWBInfo.fd_area,
                sizeof(aiseg_fd_area_t) * m_rAIAWBInfo.fd_num);
              memcpy(&m_rAIAWBInfo.fs_info, &rAIAWBInfo.fs_info,
                sizeof(aifs_fd_info_t) * m_rAIAWBInfo.fd_num);
             m_rAIAWBInfo.det_info = rAIAWBInfo.det_info;
            } else {
              m_rAIAWBInfo.i4OutputValid = 0;
            }
          }
          m_rAIInfo.p_param = m_pParam = p_ai;
          aisa_thrd.state = AI3A_STATE_READY;

          if (m_i4suspend == 1) {
            sem_post(&m_sem_suspend);
          }
        } else {  // after init
          std::lock_guard<std::mutex> autoLock(m_aiseg_output_mtx);
          m_rAIAWBInfo.semantic_ndd = rAIAWBInfo.semantic_ndd;
          m_rAIAWBInfo.semantic_class_ver = rAIAWBInfo.semantic_class_ver;
          m_rAIAWBInfo.person_ndd = rAIAWBInfo.person_ndd;
          m_rAIAWBInfo.person_class_ver = rAIAWBInfo.person_class_ver;
          m_rAIAWBInfo.i4sa_bufsize = m_i4SA_bufSize;
          m_rAIAWBInfo.i4sa_dumpsize = m_i4SA_bufSize;
        }
      }

      // dump dbg output
      if (m_i4DumpdbgEnable) {
        static MUINT32 count = 0;
        char fileName[FILE_NAME_SIZE];
        char folderName[FILE_NAME_SIZE];
        int32_t frame_id = m_rAIAWBInfo.u4MagicNum_SA;
        MINT32 size;
        size = rAIInfo.i4_dbg_size;
        AI3A_LOG_LV(AI3A_LOG_LV0,
          "pdbg_out = %p, dump size = %d\n",
          rAIInfo.p_dbg_out, size);
        strncpy(folderName, "/data/vendor/camera_dump/dbgout", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/dbgout/dbgout_%d_%d.raw", count++,
                 frame_id);
        if (ret > 0) {
          if (dumpBuf(fileName, folderName,
              reinterpret_cast<void*>(rAIInfo.p_dbg_out), size)) {
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[dump dbg out] %s\n", fileName);
          }
        }
      }

      // dump SA map
      if (m_i4DumpMapEnable) {
        static MUINT32 count = 0;
        char fileName[FILE_NAME_SIZE];
        char folderName[FILE_NAME_SIZE];
        int32_t frame_id = m_rAIAWBInfo.u4MagicNum_SA;
        MINT32 size;
        size = m_rAIAWBInfo.i4sa_dumpsize;
        AI3A_LOG(
          "dump size = %d\n", size);
        strncpy(folderName, "/data/vendor/camera_dump/map", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
          "/data/vendor/camera_dump/map/sa_map_%d_%d.raw", m_dump_count,
          frame_id);
        if (ret > 0) {
          if (dumpAISA(fileName, folderName,
                     reinterpret_cast<void*>(m_rAIAWBInfo.p_sa_buf), size)) {
            AI3A_LOG(
            "[dump map] %s\n", fileName);
          }
        }
      }

      // dump SA map2
      if (m_i4DumpMapEnable) {
        static MUINT32 count = 0;
        char fileName[FILE_NAME_SIZE];
        char folderName[FILE_NAME_SIZE];
        int32_t frame_id = m_rAIAWBInfo.u4MagicNum_SA;
        MINT32 size;
        size = m_rAIAWBInfo.i4sa_dumpsize;
        AI3A_LOG(
          "dump size = %d\n", size);
        strncpy(folderName, "/data/vendor/camera_dump/map", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
          "/data/vendor/camera_dump/map/sa_map2_%d_%d.raw", m_dump_count,
          frame_id);
        if (ret > 0) {
          if (dumpAISA(fileName, folderName,
                     reinterpret_cast<void*>(m_rAIAWBInfo.p_sa_buf2), size)) {
            AI3A_LOG(
              "[dump map2] %s\n", fileName);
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
          "dump size = %d\n", size);
        strncpy(folderName, "/data/vendor/camera_dump/map", FILE_NAME_SIZE);
        ret = snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/map/aisa_map.bin");
        if (ret > 0) {
          if (dumpAISA(fileName, folderName,
                     reinterpret_cast<void*>(m_rAIAWBInfo.p_sa_buf), size)) {
            AI3A_LOG_LV(AI3A_LOG_LV0,
              "[dump AISA bin] %s\n", fileName);
          }
        }
      }

      // dump SA map buf by AISEG_MAP_INDEX (p2)
      if (m_i4DumpMapEnable) {
        for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
          if (m_rAIAWBInfo.map_buf[i].semantic_buf != NULL) {
            char fileName[FILE_NAME_SIZE];
            char folderName[FILE_NAME_SIZE];
            int32_t size;
            size = m_rAIAWBInfo.map_buf[i].map_width *
                   m_rAIAWBInfo.map_buf[i].map_height * 2;
            strncpy(folderName, "/data/vendor/camera_dump/map", FILE_NAME_SIZE);
            ret = snprintf(fileName, sizeof(fileName),
              "/data/vendor/camera_dump/map/"
              "sa_map_MapIdx%d_%d_%" PRId64 ".raw", i,
              m_dump_count, m_rAIAWBInfo.u4MagicNum_SA);
            if (ret > 0) {
              if (dumpAISA(fileName, folderName,
                reinterpret_cast<void*>
                (m_rAIAWBInfo.map_buf[i].semantic_buf->getBufVA(0)), size)) {
                AI3A_LOG("[dump map2] %s dump_ptr(%#" PRIxPTR ")\n", fileName,
                m_rAIAWBInfo.map_buf[i].semantic_buf->getBufVA(0));
              }
            }
            AI3A_LOG("dump size(%d) file(%s) dump_ptr(%#" PRIxPTR ")\n", size,
              fileName, m_rAIAWBInfo.map_buf[i].semantic_buf->getBufVA(0));
          }
        }
      }
      break;
#if 0
    case AI3A_THREAD_E2E:
      {
        std::lock_guard<std::mutex> autoLock(aiga_thrd.state_mtx);

        if (aiga_thrd.state == AI3A_STATE_WAIT_UNINIT) {
          m_rAIInfo.eGaState = aiga_thrd.state = AI3A_STATE_UNINIT;
          if (!aiga_thrd.adb_disable) {
            m_rAIInfo.p_aimember = m_pAimember = p_ai;

            ThreadAI3A::getInstance(m_pThreadAI3A_E2E)
              ->postCmd(NULL, AI3A_THREAD_E2E, m_rAIInfo);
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
              ->postCmd(m_yuvBuf, AI3A_THREAD_FS, m_rAIInfo);
          }
        } else if (aifs_thrd.state != AI3A_STATE_INIT) {
          m_rAIAWBInfo.i4SensorDev = rAIAWBInfo.i4SensorDev;

          if (rAIAWBInfo.fs_output.fs_output_valid == 1) {
            m_rAIAWBInfo.fs_output = rAIAWBInfo.fs_output;
            m_rAIAWBInfo.fs_output.fs_dumpsize = m_i4FS_dumpSize;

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
#endif
    default:
      break;
  }

    AI3A_LOG_IF(m_i4DgbLog,
      "[%d][SA] MagicNum_SA(%" PRIu64 ") AISA_state(%d) ori(%d) buf_size(%d) "
      "m_i4queueLen(%d) m_p2_map_num(%d)"
      "[sa_buf] buf(%p) nddbuf(%p) ver(%d) ndd_size(%d/%d)"
      "[sa_buf2] buf2(%p) nddbuf2(%p) ver2(%d) ndd_size(%d/%d)"
      "[sa_p2_r1_buf] buf(%#" PRIxPTR ") "
      "[sa_p2_r3_buf] buf(%#" PRIxPTR ") \n",
      m_sensor_idx,
      m_rAIAWBInfo.u4MagicNum_SA, aisa_thrd.state, m_rAIAWBInfo.i4orientation,
      m_rAIAWBInfo.i4sa_bufsize, m_i4queueLen, m_p2_map_num,
      m_rAIAWBInfo.p_sa_buf, m_rAIAWBInfo.semantic_ndd.buf,
      m_rAIAWBInfo.semantic_class_ver,
      m_rAIAWBInfo.semantic_ndd.buf_size, m_rAIAWBInfo.semantic_ndd.max_size,
      m_rAIAWBInfo.p_sa_buf2, m_rAIAWBInfo.person_ndd.buf,
      m_rAIAWBInfo.person_class_ver,
      m_rAIAWBInfo.person_ndd.buf_size, m_rAIAWBInfo.person_ndd.max_size,
      (m_rAIAWBInfo.map_buf[0].semantic_buf == NULL) ? (NULL) :
        (m_rAIAWBInfo.map_buf[0].semantic_buf->getBufVA(0)),
      (m_rAIAWBInfo.map_buf[1].semantic_buf == NULL) ? (NULL) :
        (m_rAIAWBInfo.map_buf[1].semantic_buf->getBufVA(0)));
  return MTRUE;
}

MBOOL AisegMgr::doErrorHandling(AI3A_Thread rAI3A_thread,
                               aiseg_info_t rAIAWBInfo,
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
#if 0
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
#endif
    default:
      break;
  }
  AI3A_LOG(
    "rAI3A_thread(%d) state sa/ga/fa(%d/%d/%d)\n",
    rAI3A_thread,
    aisa_thrd.state, aiga_thrd.state, aifs_thrd.state);
  return MTRUE;
}

MBOOL AisegMgr::getP1GGMSetting(p1ggm_setting_t& GGMsetting) {
  GGMsetting = m_rP1GGMsetting;

  AI3A_LOG_IF(m_i4DgbLog, "GGMtable[64]=%d , GGMtable[128]=%d \n",
              GGMsetting.i4GGMtable[64],
              GGMsetting.i4GGMtable[128]);

  return MTRUE;
}

MBOOL AisegMgr::getAIAWBDumpInfo(MINT32 magicNum,
                                        AIAWB_DUMP_T& rAIAWBDumpInfo) {
  rAIAWBDumpInfo.i4sa_bufsize = m_rAIAWBInfo.i4sa_bufsize;
  rAIAWBDumpInfo.p_sa_buf = m_rAIAWBInfo.p_sa_buf;
  rAIAWBDumpInfo.u4MagicNum_SA = m_rAIAWBInfo.u4MagicNum_SA;
  rAIAWBDumpInfo.i4orientation = m_rAIAWBInfo.i4orientation;

  // rAIAWBDumpInfo.rCRZCfg.crop_rect = m_rAIAWBInfo.rCRZCfg.crop_rect;
  // rAIAWBDumpInfo.rCRZCfg.dst_size = m_rAIAWBInfo.rCRZCfg.dst_size;
  // rAIAWBDumpInfo.rCRZCfg.img_size = m_rAIAWBInfo.rCRZCfg.img_size;

  // rAIAWBDumpInfo.rRRZCfg.crop_rect = m_rAIAWBInfo.rRRZCfg.crop_rect;
  // rAIAWBDumpInfo.rRRZCfg.dst_size = m_rAIAWBInfo.rRRZCfg.dst_size;

  // rAIAWBDumpInfo.i4ga_bufsize = m_rAIAWBInfo.i4ga_bufsize;
  // rAIAWBDumpInfo.p_ga_buf = m_rAIAWBInfo.p_ga_buf;

  AI3A_LOG_LV(AI3A_LOG_LV0,
      "magicnum = %d, i4sa_bufsize(%d) p_sa_buf(%p) orientation(%d)",
      magicNum, rAIAWBDumpInfo.i4sa_bufsize,
      rAIAWBDumpInfo.p_sa_buf, rAIAWBDumpInfo.i4orientation);

  return MTRUE;
}

MBOOL AisegMgr::setMaxFPS(MINT32 i4MaxFPS) {
  if (m_i4MaxFPS != i4MaxFPS) {
    m_i4MaxFPS = i4MaxFPS;
    m_u4ExposureTime = 1;
    AI3A_LOG(
      "[%d] m_i4MaxFPS(%d) \n", m_sensor_idx, m_i4MaxFPS);
  }

  return MTRUE;
}

MBOOL AisegMgr::setExposureTime(MUINT32 u4ExposureTime) {
  if ((u4ExposureTime != 0) && (m_u4ExposureTime != u4ExposureTime)) {
    m_u4ExposureTime = u4ExposureTime;
    m_i4RealFPS = 1000000 / m_u4ExposureTime;

    if (m_i4RealFPS >= m_i4MaxFPS)
      m_i4RealFPS = m_i4MaxFPS;

    aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aisa_thrd.pv_fps);
    aiga_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aiga_thrd.pv_fps);
    aifs_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aifs_thrd.pv_fps);

    AI3A_LOG(
      "[%d] m_i4MaxFPS(%d) m_i4RealFPS(%d) m_i4SkipFrame_ref"
      " SA/GA/FS(%d/%d/%d)\n", m_sensor_idx, m_i4MaxFPS, m_i4RealFPS,
      aisa_thrd.skipframe_ref, aiga_thrd.skipframe_ref,
      aifs_thrd.skipframe_ref);
  }
  return MTRUE;
}

MBOOL AisegMgr::getAi3aRuntimeEnable(AITHREAD_CTRL_T& rAIthrd_ctrl,
                                    AIInfo_T rAIInfo) {
  if (rAIInfo.u4ISO >= rAIthrd_ctrl.runtime_iso_thr) {
    if (rAIthrd_ctrl.runtime_enable == 1) {
      rAIthrd_ctrl.runtime_count++;
      if (rAIthrd_ctrl.runtime_count > rAIthrd_ctrl.runtime_cnt_thr) {
        rAIthrd_ctrl.runtime_enable = 0;
        rAIthrd_ctrl.runtime_count = 0;
        AI3A_LOG(
        "[%d] enable->disable\n", m_sensor_idx);
        // clear output
        uint32_t magic_num = 0;
        m_rAIAWBInfo.map_sp = NULL;
        for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
          m_rAIAWBInfo.map_buf[i].semantic_buf = NULL;
        }

        magic_num = m_rAIAWBInfo.u4MagicNum_SA;
        memset(&m_rAIAWBInfo, 0, sizeof(aiseg_info_t));
        m_rAIAWBInfo.u4MagicNum_SA = magic_num;
        m_rAIAWBInfo.i4SAenable = 0;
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
        AI3A_LOG(
        "[%d] disable->enable\n", m_sensor_idx);
      }
    } else {
      rAIthrd_ctrl.runtime_count = 0;
    }
  }
  AI3A_LOG_IF(
    m_i4DgbLog,
    "[%d][Runtime] ISO(%d) ISOThr(%d) countThr(%d) count(%d) "
    "enable(%d)\n",
     m_sensor_idx, rAIInfo.u4ISO, rAIthrd_ctrl.runtime_iso_thr,
    rAIthrd_ctrl.runtime_cnt_thr, rAIthrd_ctrl.runtime_count,
    rAIthrd_ctrl.runtime_enable);

  return MTRUE;
}

MBOOL AisegMgr::calculateRotateDegree(
      std::shared_ptr<NSCam::Utils::SensorProvider> sp, MINT32& Rot) {
  NSCam::Utils::SensorData acceDa;
  MBOOL acceDaVd = 0;

  if (sp) {
    acceDaVd = sp->getLatestSensorData(
    NSCam::Utils::SENSOR_TYPE_ACCELERATION, acceDa);
  } else {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
      "[calculateRotateDegree][%d] SensorProvider is NULL", m_sensor_idx);
    return MFALSE;
  }

  if (acceDaVd && acceDa.timestamp) {
    float X, Y, Z;
    float OneEightyOverPi = 57.29577957855f;
    float magnitude;
    float angle;

    X = -(acceDa.acceleration[0]);
    Y = -(acceDa.acceleration[1]);
    Z = -(acceDa.acceleration[2]);
    magnitude = X * X + Y * Y;

    float sum = sqrt(X * X + Y * Y + Z * Z);

    AI3A_LOG_IF(m_i4DgbLog, "[%s()] Acc(%f,%f,%f,%" PRId64 ") magnitude(%f) "
    "sqrt_sum(%f)",
    __FUNCTION__,
    acceDa.acceleration[0], acceDa.acceleration[1], acceDa.acceleration[2],
    acceDa.timestamp, magnitude, sum);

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
        "[%d] keep previous orientation : Rot(%d), "
        "m_i4Ori(%d), m_i4SensorRot(%d)",
        m_sensor_idx, Rot, m_i4Ori, m_i4SensorRot);
      return MTRUE;
      // MY_LOGW("magnitude too small, cannot trust");
    }
  }

  return MFALSE;
}

MBOOL AisegMgr::setOriInfo(Ori_T& rOri) {
  // Get sensor orientation
  m_i4SensorRot = rOri.i4SensorOrientation;
  m_i4SensorFacing = rOri.i4Facing;
  if (m_i4SensorFacing == MTK_LENS_FACING_BACK) {
    m_i4SensorRot -= 90;
  } else if (m_i4SensorFacing == MTK_LENS_FACING_FRONT) {
    m_i4SensorRot -= 270;
  } else {
    m_i4SensorRot = 0;
  }
  AI3A_LOG(
    "[%d] m_i4SensorFacing = %d, m_i4SensorRot = %d \n",
    m_sensor_idx, m_i4SensorFacing, m_i4SensorRot);

  return MTRUE;
}

MBOOL AisegMgr::initBuf(AI3A_Thread rAI3A_thread, AIInfo_T& rAIInfo) {
  m_i4SA_bufSize = m_i4SA_dumpSize = rAIInfo.i4_sa_bufSize;
  m_rAIInfo.p_param = m_pParam = rAIInfo.p_param;

  {
    std::lock_guard<std::mutex> autoLock(algo_init);
    m_algo_init_done = 0;
    AI3A_LOG("[%d] finish init: m_algo_init_done(%d)",
      m_sensor_idx, m_algo_init_done);
  }

  if (!m_ndd_enable) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%d] Not allocate ndd buffer! m_ndd_enable(%d)",
      m_sensor_idx, m_ndd_enable);
    return MTRUE;
  }

  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      m_semantic_ndd.max_size = rAIInfo.semantic_ndd.max_size;
      m_semantic_ndd.buf_size = rAIInfo.semantic_ndd.buf_size;
      m_person_ndd.max_size = rAIInfo.person_ndd.max_size;
      m_person_ndd.buf_size = rAIInfo.person_ndd.buf_size;

      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        m_map_ndd[i].max_size = rAIInfo.map_ndd[i].max_size;
        m_map_ndd[i].buf_size = rAIInfo.map_ndd[i].buf_size;

        for (int32_t j = 0; j < AIOUTPUT_BUF_NUM; j++) {
          m_ndd_OutBuf[i][j] = (m_map_ndd[i].max_size > 0) ?
            ((unsigned char*)malloc(m_map_ndd[i].max_size)) : NULL;
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%d] m_ndd_OutBuf[%d][%d]:%p size(%d)",
            m_sensor_idx,
            i, j, m_ndd_OutBuf[i][j], m_map_ndd[i].max_size);
        }
      }

      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
        if (m_semantic_ndd.max_size > 0) {
          m_AISA_OutBuf[i] = (unsigned char*)malloc(m_semantic_ndd.max_size);
        } else {
          m_AISA_OutBuf[i] = NULL;
        }

        if (m_person_ndd.max_size > 0) {
          m_AISA_OutBuf_2[i] = (unsigned char*)malloc(m_person_ndd.max_size);
        } else {
          m_AISA_OutBuf_2[i] = NULL;
        }

        AI3A_LOG_LV(AI3A_LOG_LV0,
          "[%d] m_AISA_OutBuf[%d]:%p size(%d) m_AISA_OutBuf_2[%d]:%p size(%d)",
          m_sensor_idx,
          i, m_AISA_OutBuf[i], m_semantic_ndd.max_size,
          i, m_AISA_OutBuf_2[i], m_person_ndd.max_size);
      }
      m_semantic_ndd.buf = m_AISA_OutBuf[m_i4SA_bufIndex];
      m_person_ndd.buf = m_AISA_OutBuf_2[m_i4SA_bufIndex];
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        m_map_ndd[i].buf = m_ndd_OutBuf[i][m_i4SA_bufIndex];
      }
      m_i4SA_bufIndex = (m_i4SA_bufIndex + 1) % AIOUTPUT_BUF_NUM;

      AI3A_LOG_LV(AI3A_LOG_LV0,
        "[%d][SA] samantic_buf(%p) person_buf(%p) SA_bufIndex(%d) "
        "AISA_state(%d) m_pParam(%p)",
        m_sensor_idx,
        m_semantic_ndd.buf, m_person_ndd.buf,
        m_i4SA_bufIndex, aisa_thrd.state, m_pParam);

      break;
#if 0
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
#endif
  }

  return MTRUE;
}

MBOOL AisegMgr::uninitBuf(AI3A_Thread rAI3A_thread) {
  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
        if (m_AISA_OutBuf[i] != NULL)
          free(m_AISA_OutBuf[i]);
        if (m_AISA_OutBuf_2[i] != NULL)
          free(m_AISA_OutBuf_2[i]);

        AI3A_LOG(
          "[%d] m_AISA_OutBuf[%d]: %p -> NULL", m_sensor_idx,
          i, m_AISA_OutBuf[i]);
        m_AISA_OutBuf[i] = NULL;
        m_AISA_OutBuf_2[i] = NULL;
      }

      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        for (int32_t j = 0; j < AIOUTPUT_BUF_NUM; j++) {
          if (m_ndd_OutBuf[i][j] != NULL)
            free(m_ndd_OutBuf[i][j]);

          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%d] m_ndd_OutBuf[%d][%d]:%p -> NULL",
            m_sensor_idx, i, j, m_ndd_OutBuf[i][j]);
          m_ndd_OutBuf[i][j] = NULL;
        }
      }

      m_rAIInfo.p_param = m_pParam = NULL;
      aisa_thrd.state = m_rAIInfo.eSaState = AI3A_STATE_READYTOINIT;

      sem_post(&aisa_thrd.sem_stop);
      AI3A_LOG("[%d][AISA]wait ++\n", m_sensor_idx);
      // "[%s()][AISA]wait ++: sem_stop(%d)\n", __FUNCTION__,
      // aisa_thrd.sem_stop);
      break;
#if 0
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
#endif
  }
  return MTRUE;
}
#if 0
MBOOL AisegMgr::preprocess(const aao_raw_data* aaoBuf) {
  eAIGA_RETURN_CODE ret;
  AI3A_LOG_LV(AI3A_LOG_LV0,
    "[%s] aao(%p) m_pAimember(%p)\n", __FUNCTION__, aaoBuf, m_pAimember);

  if ((m_pAimember != NULL) && (aiga_thrd.state == AI3A_STATE_READY)
      && (aiga_thrd.skipframe == 0)) {
      ret = aiga_hls_preprocess(const_cast<aao_raw_data*>(aaoBuf), m_pAimember);
      if (ret != eAIGA_RETURN_SUCCESS)
        AI3A_LOG_IF(m_i4DgbLog, "[%s][%d] aiga_hls_preprocess ret: %d",
        __FUNCTION__, m_sensor_idx, ret);
  } else {
      AI3A_LOG_IF(m_i4DgbLog, "[%s][%d] skip preprocess\n",
       __FUNCTION__, m_sensor_idx);
  }

  return MTRUE;
}
#endif
MBOOL AisegMgr::AI3AO_release(AI3A_Thread rAI3A_thread, int64_t ai3ao_id) {
  int32_t need_release = 0;
  // AAA_TRACE_D("AI3AO_release");
  std::lock_guard<std::mutex> autoLock(m_AI3AO_Mtx);

  std::vector<int64_t>::iterator it_sa = std::find(aisa_ai3ao_id.begin(),
    aisa_ai3ao_id.end(), ai3ao_id);
  std::vector<int64_t>::iterator it_fa = std::find(aifa_ai3ao_id.begin(),
    aifa_ai3ao_id.end(), ai3ao_id);

  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      if (it_sa != aisa_ai3ao_id.end()) {  // found ai3ao id
        aisa_ai3ao_id.erase(it_sa);
        if (it_fa == aifa_ai3ao_id.end()) {
          need_release = 1;
        }
        AI3A_LOG_IF(m_i4DgbLog,
          "[%d] ai3ao found in aisa: id(%#lx) need_release(%d) \n",
          m_sensor_idx, ai3ao_id, need_release);
      } else {
        AI3A_LOG_IF(m_i4DgbLog,
          "[%d] ai3ao not found in aisa: id(%#lx) \n",
          m_sensor_idx, ai3ao_id);
      }

    break;
    case AI3A_THREAD_FS:
      if (it_fa != aifa_ai3ao_id.end()) {  // found ai3ao id
        aifa_ai3ao_id.erase(it_fa);
        if (it_sa == aisa_ai3ao_id.end()) {
          need_release = 1;
        }
        AI3A_LOG_IF(m_i4DgbLog,
          "[%d] ai3ao found in aifa: id(%#lx) need_release(%d) \n",
          m_sensor_idx, ai3ao_id, need_release);
      } else {
        AI3A_LOG_IF(m_i4DgbLog,
          "[%d] ai3ao not found in aifa: id(%#lx) \n",
          m_sensor_idx, ai3ao_id);
      }
    break;
  }

  if (need_release == 1) {
    // ai3ao_release_id.push_back(ai3ao_id);
    notifyAi3ao(ai3ao_id);
    AI3A_LOG_IF(m_i4DgbLog, "[%d] notifyAi3ao ai3ao id (%#lx) used_num(%ld)\n",
      m_sensor_idx, ai3ao_id, aisa_ai3ao_id.size());
  }
  // AAA_TRACE_END_D;
  return MTRUE;
}

MBOOL  AisegMgr::AI3AO_used(AI3A_Thread rAI3A_thread, int64_t ai3ao_id) {
  // AAA_TRACE_D("AI3AO_used");
  std::lock_guard<std::mutex> autoLock(m_AI3AO_Mtx);
  switch (rAI3A_thread) {
    case AI3A_THREAD_SEG:
      aisa_ai3ao_id.push_back(ai3ao_id);
      AI3A_LOG_IF(m_i4DgbLog, "[%d] [AISA] use ai3ao id(%#lx) used_num(%ld)\n",
        m_sensor_idx, ai3ao_id, aisa_ai3ao_id.size());
    break;
    case AI3A_THREAD_FS:
      aifa_ai3ao_id.push_back(ai3ao_id);
      AI3A_LOG_IF(m_i4DgbLog, "[%d][AIFA] use ai3ao id(%#lx)\n",
        m_sensor_idx, ai3ao_id);
    break;
  }

  std::vector<int64_t>::iterator it_ai3ao =
    std::find(ai3ao_release_id.begin(), ai3ao_release_id.end(), ai3ao_id);

  if (it_ai3ao != ai3ao_release_id.end()) {  // found ai3ao id
    ai3ao_release_id.erase(it_ai3ao);
  }

  if (m_i4DbgCatEnable) {
    AI3A_LOG("[CAT][AWB] sensor_index:%d ai3ao_used_num:%ld",
      m_sensor_idx, aisa_ai3ao_id.size());
  }

  if (aisa_ai3ao_id.size() > 6) {
    AI3A_LOG("[%d] ai3ao_used_num (%ld) > 6\n",
      m_sensor_idx, aisa_ai3ao_id.size());
    for (auto &v : aisa_ai3ao_id) {
      AI3A_LOG("[%d] ai3ao_used : (%#lx)\n",
      m_sensor_idx, v);
    }
    if (m_i4ptr_log) {
      CAM_ULOGM_ASSERT(false, "ai3ao_used_num > 6");
    }
  }
  // AAA_TRACE_END_D;
  return MTRUE;
}

MBOOL AisegMgr::setFDInfo(MVOID* a_sFaces,
                MINT32 i4tgwidth, MINT32 i4tgheight) {
  MtkCameraFaceMetadata* pFaces =
      reinterpret_cast<MtkCameraFaceMetadata*>(a_sFaces);

  MUINT32 ifaceIdx = 0;
  int32_t face_max = AISEG_MAX_FD_METER_AREAS;

  if (pFaces == NULL) {
    AI3A_LOG_LV(AI3A_LOG_LV0,
      "[%s()] FD window is NULL pointer \n", __FUNCTION__);
    return MTRUE;
  }

  // Clear m_eAWBFDArea content
  memset(&fd_area, 0, sizeof(fd_area));
  m_genderNum = 0;
  m_poseNum = 0;
  m_landmarkNum = 0;

  m_fd_enable = MTRUE;

    // if (m_fd_enable == MTRUE) {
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
        "[%s()] fd_count(%d) genderNum(%d) poseNum(%d) landmarkNum(%d)\n",
        __FUNCTION__,
        m_fd_area_cnt, m_genderNum, m_poseNum, m_landmarkNum);
      for (ifaceIdx = 0; ifaceIdx < m_fd_area_cnt; ifaceIdx++) {
        /*
        if ((ifaceIdx >= AI3A_MAX_FD_METER_AREAS) ||
            (ifaceIdx >= MAX_AI3A_FD_COUNT)) {
          AI3A_LOG_LV(AI3A_LOG_LV0,
            "[%s()] face Count Idx(%d)/MAX_AI3A_FD_COUNT(%d)/"
            "AI3A_MAX_FD_METER_AREAS(%d) mismatch \n",
            __FUNCTION__, ifaceIdx, MAX_AI3A_FD_COUNT,
            AI3A_MAX_FD_METER_AREAS);
          break;
        }
        */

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
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X0] =
              pFaces->leyex0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y0] =
              pFaces->leyey0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X1] =
              pFaces->leyex1[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y1] =
              pFaces->leyey1[ifaceIdx];

          // left eye, up/down
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UX] =
              pFaces->leyeux[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UY] =
              pFaces->leyeuy[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DX] =
              pFaces->leyedx[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DY] =
              pFaces->leyedy[ifaceIdx];

          // right eye
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X0] =
              pFaces->reyex0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y0] =
              pFaces->reyey0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X1] =
              pFaces->reyex1[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y1] =
              pFaces->reyey1[ifaceIdx];

          // right eye, up/down
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UX] =
              pFaces->reyeux[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UY] =
              pFaces->reyeuy[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DX] =
              pFaces->reyedx[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DY] =
              pFaces->reyedy[ifaceIdx];

          // mouth
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X0] =
              pFaces->mouthx0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y0] =
              pFaces->mouthy0[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X1] =
              pFaces->mouthx1[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y1] =
              pFaces->mouthy1[ifaceIdx];

          // nose
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_X0] =
              pFaces->nosex[ifaceIdx];
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_Y0] =
              pFaces->nosey[ifaceIdx];
        }

        // Gender
        fd_area[ifaceIdx].gender_info = pFaces->GenderLabel[ifaceIdx];

        // race
        fd_area[ifaceIdx].race_label = pFaces->RaceLabel[ifaceIdx];
        for (int32_t i = 0; i < FD_RACE_CV_CNT; i++) {
          fd_area[ifaceIdx].race_cv[i] = pFaces->RaceCV[ifaceIdx][i];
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

        if (pFaces->fa_cv[ifaceIdx] > 0) {
          // left eye
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X0] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y0] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X1] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y1] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UY] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DY] *
                  2000 / i4tgheight;

          // right eye
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X0] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y0] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y0] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X1] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y1] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y1] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UY] *
                  2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DX] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DX] *
                  2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DY] =
              -1000 +
              fd_area[ifaceIdx]
                      .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DY] *
                  2000 / i4tgheight;

          // mouth
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X0] =
              -1000 + fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X0] *
              2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y0] =
              -1000 + fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y0] *
              2000 / i4tgheight;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X1] =
              -1000 + fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X1] *
              2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y1] =
              -1000 + fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y1] *
              2000 / i4tgheight;

          // nose
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_X0] =
              -1000 + fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_X0] *
              2000 / i4tgwidth;
          fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_Y0] =
              -1000 + fd_area[ifaceIdx]
              .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_Y0] *
              2000 / i4tgheight;
        }

        AI3A_LOG_IF(m_i4DgbLog,
            "[%s():Landmark][LEFT_EYE] Left: (%d,%d), Right:(%d,%d), "
            "Up:(%d,%d), Down:(%d,%d)\n",
            __FUNCTION__,
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X0],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y0],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_X1],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_Y1],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UX],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_UY],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DX],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_LEFT_EYE][AISEG_LANDMARK_DY]);

        AI3A_LOG_IF(m_i4DgbLog,
            "[%s():Landmark][RIGHT_EYE] Left: (%d,%d), Right:(%d,%d), "
            "Up:(%d,%d), Down:(%d,%d)\n",
            __FUNCTION__,
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X0],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y0],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_X1],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_Y1],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UX],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_UY],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DX],
            fd_area[ifaceIdx]
                .landmark[AISEG_LANDMARK_RIGHT_EYE][AISEG_LANDMARK_DY]);

        AI3A_LOG_IF(m_i4DgbLog,
                "[%s():Landmark][MOUTH] Left: (%d,%d), Right:(%d,%d)\n",
                __FUNCTION__,
                fd_area[ifaceIdx]
                    .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X0],
                fd_area[ifaceIdx]
                    .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y0],
                fd_area[ifaceIdx]
                    .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_X1],
                fd_area[ifaceIdx]
                    .landmark[AISEG_LANDMARK_MOUTH][AISEG_LANDMARK_Y1]);

        AI3A_LOG_IF(m_i4DgbLog,
                "[%s():Landmark][NOSE] Center: (%d,%d)\n", __FUNCTION__,
                fd_area[ifaceIdx]
                    .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_X0],
                fd_area[ifaceIdx]
                    .landmark[AISEG_LANDMARK_NOSE][AISEG_LANDMARK_Y0]);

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
    // }

  return MTRUE;
}

MINT32 AisegMgr::calSkipFrame(MINT32 real_fps, MINT32 target_fps) {
  int32_t skipframe_ref = 0;

  // test mode
  if (m_test_mode) {
    skipframe_ref = m_test_dropframe;
    return skipframe_ref;
  }

  if (target_fps > 0) {
    skipframe_ref = (real_fps > target_fps) ?
      ((ceil(static_cast<double>(real_fps)/static_cast<double>(target_fps)))
         - 1) : 0;
  } else {
    skipframe_ref = -1;
  }

  AI3A_LOG_IF(m_i4DgbLog,
    "[%d] calSkipFrame - real_fps(%d) target_fps(%d) skipframe_ref(%d)",
    m_sensor_idx, real_fps, target_fps,
    skipframe_ref);

  return skipframe_ref;
}

int32_t AisegMgr::getAisegOutput(aiseg_info_t& rAIAWBInfo) {
  rAIAWBInfo.map_sp = NULL;
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    rAIAWBInfo.map_buf[i].semantic_buf = NULL;
  }

  {
    std::lock_guard<std::mutex> autoLock(m_aiseg_output_mtx);
    rAIAWBInfo = m_rAIAWBInfo;
  }

  if (m_i4ptr_log) {
    MY_LOGD("[%d] getAisegOutput - ptr_object(%p) use_count(%ld)",
      m_sensor_idx, rAIAWBInfo.map_sp.get(),
      rAIAWBInfo.map_sp.use_count());

    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      if (rAIAWBInfo.map_buf[i].semantic_buf != NULL)
        AI3A_LOG("[%d] map_buf[%d] ptr_use_cnt(%ld)",
        m_sensor_idx, i, rAIAWBInfo.map_buf[i].semantic_buf.use_count());
    }
  }

  AI3A_LOG(
    "[%d][semantic]map(%p) ver(%d) ndd(%p) nddsize(%d/%d) "
    "[person]map2(%p) ver2(%d) ndd2(%p) nddsize(%d/%d)\n",
    m_sensor_idx,
    rAIAWBInfo.p_sa_buf, rAIAWBInfo.semantic_class_ver,
    rAIAWBInfo.semantic_ndd.buf, rAIAWBInfo.semantic_ndd.buf_size,
    rAIAWBInfo.semantic_ndd.max_size,
    rAIAWBInfo.p_sa_buf2, rAIAWBInfo.person_class_ver,
    rAIAWBInfo.person_ndd.buf, rAIAWBInfo.person_ndd.buf_size,
    rAIAWBInfo.person_ndd.max_size);

  return true;
}

int32_t AisegMgr::doAISegCap(aiseg_mgr_calc_t& cap_info) {
  AIInfo_T rAIInfo = {};

  // create sensor provider for capture
  if (SensorProvider_cap == NULL) {
    SensorProvider_cap = NSCam::Utils::
      SensorProvider::createInstance("aiseg_cap");

    if (SensorProvider_cap != NULL) {
      MUINT32 interval = 60;

      if (SensorProvider_cap->enableSensor(
          NSCam::Utils::SENSOR_TYPE_ACCELERATION, interval)) {
        AI3A_LOG("[aiseg_cap] enable SensorProvider success");
      } else {
        CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
                  "[aiseg_cap] enable SensorProvider fail");
      }
    }
  }

  calculateRotateDegree(SensorProvider_cap, m_i4orientation);
  rAIInfo.i4SensorIdx = m_sensor_idx;
  rAIInfo.p_sa_buf = cap_info.semantic_map;
  rAIInfo.p_sa_buf2 = cap_info.person_map;
  rAIInfo.i4Orientation = m_i4orientation;
  rAIInfo.i4windownum_x = cap_info.aao_windownum_x;
  rAIInfo.i4windownum_y = cap_info.aao_windownum_y;
  rAIInfo.i4SA_cap_model = aisa_cap.modelname;
  rAIInfo.vpubuff_info.crzobuff = cap_info.yuv;
  rAIInfo.vpubuff_info.crzo_fd = cap_info.yuv_fd;
  rAIInfo.rCRZCfg.x = cap_info.ai3ao_size.x;
  rAIInfo.rCRZCfg.y = cap_info.ai3ao_size.y;
  rAIInfo.rCRZCfg.width = cap_info.ai3ao_size.width;
  rAIInfo.rCRZCfg.height = cap_info.ai3ao_size.height;
  rAIInfo.db_param = m_Featurebuff;

  // dump TRAW yuv
  if (m_i4DumpCrzoEnable) {
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];
    int32_t ret = 0;
    int32_t size = rAIInfo.rCRZCfg.width * rAIInfo.rCRZCfg.height * 1.5;
    static uint32_t count = 0;

    strncpy(folderName, "/data/vendor/camera_dump/crzo", FILE_NAME_SIZE);
    ret = snprintf(fileName, sizeof(fileName),
      "/data/vendor/camera_dump/crzo/traw_yuv_%d.raw", count++);
    if (ret >= 0) {
      if (dumpBuf(fileName, folderName, reinterpret_cast<void*>(cap_info.yuv),
                  size)) {
        AI3A_LOG("[dump crzo] %s\n", fileName);
      }
    }
  }

  ThreadAISEG::doAISeg(rAIInfo);

  // destroy sensor provider
  if (SensorProvider_cap != NULL) {
    SensorProvider_cap->disableSensor(
      NSCam::Utils::SENSOR_TYPE_ACCELERATION);
    SensorProvider_cap = NULL;
    AI3A_LOG("[aiseg_cap] disable SensorProvider success");
  }
  return true;
}

int32_t AisegMgr::suspend() {
  {
    std::lock_guard<std::mutex> autoLock(aisa_thrd.state_mtx);
    m_i4suspend = 1;
    AI3A_LOG_IF(m_i4DgbLog,
      "[%s()][%d] aisa_state(%d)\n", __FUNCTION__, m_sensor_idx,
      aisa_thrd.state);
    if (aisa_thrd.state == AI3A_STATE_READY) {
      ThreadAISEG::suspend(m_pParam);
      m_i4suspend = 0;
    } else if (!((aisa_thrd.state == AI3A_STATE_PROCESS) ||
                  (aisa_thrd.state == AI3A_STATE_RUN))) {
      m_i4suspend = 0;
    }
  }

  // need to wait aiseg thread finish
  if (m_i4suspend == 1) {
     struct timespec ts;
     if (clock_gettime(CLOCK_REALTIME, &ts) == -1)
       CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC, "error in gettime!\n");

       ts.tv_sec += 1;
       int s = sem_timedwait(&m_sem_suspend, &ts);
       if (s == -1) {
         CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
         "[%s] sem_timedwait() error: AISeg is not ready. state(%d)\n",
         __FUNCTION__, aisa_thrd.state);
     } else {
       ThreadAISEG::suspend(m_pParam);
       m_i4suspend = 0;
    }
  }

  return true;
}

void* AisegMgr::doAISegCap_init(aiseg_mgr_calc_t& cap_info) {
  AIInfo_T rAIInfo = {};
  AIOut_T rAIOut = {};
  int32_t ret = 0;
  void* param = NULL;
  int32_t need_init_ndd_buf = 0;

  // check ndd is enable
  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  m_ndd_enable = ((ndd != NULL) && ndd->is_enable_ndd()) ? 1 : 0;

  m_i4DgbLog = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_log.enable", 0);

  readDBparam(cap_info.db_key);
  m_i4ReadFeatureDbRes = MFALSE;

  rAIInfo.i4SensorIdx = m_sensor_idx;
  rAIInfo.i4windownum_x = cap_info.aao_windownum_x;
  rAIInfo.i4windownum_y = cap_info.aao_windownum_y;
  rAIInfo.i4SA_cap_model = aisa_cap.modelname;
  rAIInfo.rCRZCfg.x = cap_info.ai3ao_size.x;
  rAIInfo.rCRZCfg.y = cap_info.ai3ao_size.y;
  rAIInfo.rCRZCfg.width = cap_info.ai3ao_size.width;
  rAIInfo.rCRZCfg.height = cap_info.ai3ao_size.height;
  rAIInfo.db_param = m_Featurebuff;
  rAIInfo.i4_sa_bufSize = cap_info.buf_size;  // allocated buf size for capture

  param = ThreadAISEG::doAISeg_init(rAIInfo, rAIOut);

  if (param != NULL) {
    std::lock_guard<std::mutex> autoLock(m_cap_mtx);
    // create sensor provider for capture
    if ((m_cap_init_user == 0) && (SensorProvider_cap == NULL)) {
      SensorProvider_cap = NSCam::Utils::
        SensorProvider::createInstance("aiseg_cap");

      if (SensorProvider_cap != NULL) {
        MUINT32 interval = 60;

        if (SensorProvider_cap->enableSensor(
            NSCam::Utils::SENSOR_TYPE_ACCELERATION, interval)) {
          AI3A_LOG("[aiseg_cap] enable SensorProvider success");
        } else {
          CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
                 "[aiseg_cap] enable SensorProvider fail");
        }
      }
    }
    need_init_ndd_buf = (m_cap_init_user == 0) ? (1) : (0);
    m_cap_init_user = m_cap_init_user + 1;
  }

  AI3A_LOG_IF(m_i4DgbLog, "[aiseg_cap] need_init_ndd_buf(%d) "
    "m_cap_init_user(%d)", need_init_ndd_buf, m_cap_init_user);

  // allocate ndd buffer
  if ((need_init_ndd_buf == 1) && m_ndd_enable) {
    m_cap_maxSize = rAIOut.semantic_ndd.max_size;
    for (int32_t i = 0; i < AIOUTPUT_BUF_NUM; i++) {
      if (rAIOut.semantic_ndd.max_size > 0) {
        m_cap_ndd_semantic[i] = (unsigned char*)malloc
          (rAIOut.semantic_ndd.max_size);
      } else {
        m_cap_ndd_semantic[i] = NULL;
      }

      if (rAIOut.person_ndd.max_size > 0) {
        m_cap_ndd_person[i] = (unsigned char*)malloc
          (rAIOut.person_ndd.max_size);
      } else {
        m_cap_ndd_person[i] = NULL;
      }

      AI3A_LOG("[%d] m_cap_ndd_semantic[%d]:%p size(%d) "
       "m_cap_ndd_person[%d]:%p size(%d)",
       m_sensor_idx,
       i, m_cap_ndd_semantic[i], rAIOut.semantic_ndd.max_size,
       i, m_cap_ndd_person[i], rAIOut.person_ndd.max_size);
    }
    m_cap_ndd_semantic_idx = 0;
    m_cap_ndd_person_idx = 0;
  } else {
    AI3A_LOG("[%d] not init ndd buf", m_sensor_idx);
  }
  return param;
}

int32_t AisegMgr::doAISegCap_run(aiseg_mgr_calc_t& cap_info) {
  AIInfo_T rAIInfo = {};

  // set sensor orientation and facing
  m_i4SensorRot = (m_i4SensorRot == -1) ? cap_info.sensor_ori : m_i4SensorRot;
  m_i4SensorFacing = (m_i4SensorFacing == -1) ? cap_info.sensor_facing :
    m_i4SensorFacing;

  calculateRotateDegree(SensorProvider_cap, m_i4orientation);

  rAIInfo.i4SensorIdx = m_sensor_idx;
  rAIInfo.p_sa_buf = cap_info.semantic_map;
  rAIInfo.p_sa_buf2 = cap_info.person_map;
  rAIInfo.i4Orientation = m_i4orientation;
  rAIInfo.i4windownum_x = cap_info.aao_windownum_x;
  rAIInfo.i4windownum_y = cap_info.aao_windownum_y;
  rAIInfo.i4SA_cap_model = aisa_cap.modelname;
  rAIInfo.vpubuff_info.crzobuff = cap_info.yuv;
  rAIInfo.vpubuff_info.crzo_fd = cap_info.yuv_fd;
  rAIInfo.rCRZCfg.x = cap_info.ai3ao_size.x;
  rAIInfo.rCRZCfg.y = cap_info.ai3ao_size.y;
  rAIInfo.rCRZCfg.width = cap_info.ai3ao_size.width;
  rAIInfo.rCRZCfg.height = cap_info.ai3ao_size.height;
  rAIInfo.i4_sa_bufSize = cap_info.buf_size;  // allocated buf size for capture
  rAIInfo.db_param = m_Featurebuff;
  rAIInfo.p_param = cap_info.aiseg_param;
  if ((cap_info.yuv_crop.s.w > 0) && (cap_info.yuv_crop.s.h > 0)) {
    rAIInfo.yuv_crop = cap_info.yuv_crop;
  } else {
    rAIInfo.yuv_crop.p.x = rAIInfo.yuv_crop.p.y = 0;
    rAIInfo.yuv_crop.s.w = m_i4tg_size_w;
    rAIInfo.yuv_crop.s.h = m_i4tg_size_h;
  }

  // ndd dump
  if (m_ndd_enable) {
    rAIInfo.p_sa_ndd_buf = m_cap_ndd_semantic[m_cap_ndd_semantic_idx];
    rAIInfo.p_sa_ndd_buf2 = m_cap_ndd_person[m_cap_ndd_person_idx];

    m_cap_ndd_semantic_idx = (m_cap_ndd_semantic_idx + 1) % AIOUTPUT_BUF_NUM;
    m_cap_ndd_person_idx = (m_cap_ndd_person_idx + 1) % AIOUTPUT_BUF_NUM;

    cap_info.semantic_map_ndd = rAIInfo.p_sa_ndd_buf;
    cap_info.person_map_ndd = rAIInfo.p_sa_ndd_buf2;
    cap_info.cap_ndd_size = m_cap_maxSize;
  } else {
    rAIInfo.p_sa_ndd_buf = NULL;
    rAIInfo.p_sa_ndd_buf2 = NULL;
  }

  // dump TRAW yuv
  if (m_i4DumpCapEnable) {
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];
    int32_t ret = 0;
    int32_t size = rAIInfo.rCRZCfg.width * rAIInfo.rCRZCfg.height * 1.5;
    static uint32_t count = 0;

    strncpy(folderName, "/data/vendor/camera_dump/crzo", FILE_NAME_SIZE);
    ret = snprintf(fileName, sizeof(fileName),
      "/data/vendor/camera_dump/crzo/traw_yuv_%d.raw", count++);
    if (ret >= 0) {
      if (dumpBuf(fileName, folderName, reinterpret_cast<void*>(cap_info.yuv),
                  size)) {
        AI3A_LOG("[dump crzo] %s\n", fileName);
      }
    }
  }

  AI3A_LOG("[aiseg_cap][%d] aiseg_param(%p) m_cap_init_user(%d) "
    "[sensor] facing/orientation(%d/%d)",
    m_sensor_idx, cap_info.aiseg_param, m_cap_init_user,
    m_i4SensorFacing, m_i4SensorRot);

  ThreadAISEG::doAISeg_run(rAIInfo);

  cap_info.semantic_class_ver = rAIInfo.semantic_class_ver;
  cap_info.person_class_ver = rAIInfo.person_class_ver;
  cap_info.det_info = rAIInfo.det_info;

  return true;
}

int32_t AisegMgr::doAISegCap_deinit(aiseg_mgr_calc_t& cap_info) {
  AIInfo_T rAIInfo = {};
  int32_t need_free_ndd_buf = 0;

  // destroy sensor provider
  {
    std::lock_guard<std::mutex> autoLock(m_cap_mtx);
    m_cap_init_user = m_cap_init_user - 1;
    if ((m_cap_init_user == 0) && (SensorProvider_cap != NULL)) {
      SensorProvider_cap->disableSensor(
        NSCam::Utils::SENSOR_TYPE_ACCELERATION);
      SensorProvider_cap = NULL;
      AI3A_LOG("[aiseg_cap] disable SensorProvider success");
    }

    need_free_ndd_buf = (m_cap_init_user == 0) ? (1) : (0);
  }

  rAIInfo.i4SensorIdx = m_sensor_idx;
  rAIInfo.i4Orientation = m_i4orientation;
  rAIInfo.i4SA_cap_model = aisa_cap.modelname;
  rAIInfo.db_param = m_Featurebuff;
  rAIInfo.p_param = cap_info.aiseg_param;

  AI3A_LOG("[aiseg_cap][%d] aiseg_param(%p) m_cap_init_user(%d)",
    m_sensor_idx, cap_info.aiseg_param, m_cap_init_user);

  ThreadAISEG::doAISeg_deinit(rAIInfo);

  // free ndd buffer
  if (need_free_ndd_buf && m_ndd_enable) {
    for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
      if (m_cap_ndd_semantic[i]) {
        free(m_cap_ndd_semantic[i]);
      }
      if (m_cap_ndd_person[i]) {
        free(m_cap_ndd_person[i]);
      }
      AI3A_LOG(
        "[%d] m_cap_ndd_semantic[%d]: %p -> NULL "
        "m_cap_ndd_person[%d]: %p -> NULL", m_sensor_idx,
        i, m_cap_ndd_semantic[i], i, m_cap_ndd_person[i]);
        m_cap_ndd_semantic[i] = NULL;
        m_cap_ndd_person[i] = NULL;
      }
  }

  return true;
}

int32_t AisegMgr::readDBparam(const aiseg_db_key_t& db) {
  AI3A_LOG("[%d]m_FeatureDBINITFlag(%d) m_i4ReadFeatureDbRes(%d)"
  " [DB_key] sensor_id(0x%x) action(%d)"
  " project(%d) sensor_mode(%d) custom_00(%d) app(%d)"
  " cameramodule(%d) sensorfeature(%d) customfeature(%d)"
  " customfeature2(%d) feature(%d) YUVSize(%d) FPS(%d)\n",
  m_sensor_idx, m_FeatureDBINITFlag, m_i4ReadFeatureDbRes,
  db.db_sensor_id, db.db_action,
  db.db_project, db.db_sensor_mode,
  db.db_custom_00, db.db_app,
  db.db_camera_module, db.db_sensor_feature,
  db.db_custom_feature, db.db_custom_feature2,
  db.db_feature, db.db_YUVSize, db.db_FPS);

  if (m_FeatureDBINITFlag == MFALSE) {
    // FeatureDB init
    m_FeatureFuncSet.print = &aiseg_log_print;
    m_FeatureHelper.sensor_idx = m_sensor_idx;
    m_FeatureHelper.db_info.map_db_path =
      sqlitemod::getDBPathFromInstall(db.db_path);
    m_FeatureHelper.db_info.parm_db_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_feature>(db.db_path);
    m_FeatureHelper.dubug_func = m_FeatureFuncSet;
    FeatureUtil_Init_In pInit = { 0, 0, 0 };
    pInit.m_helper = &m_FeatureHelper;

    FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_INIT,
      reinterpret_cast<void*>(&pInit), sizeof(FeatureUtil_Init_In),
      NULL, 0);

    m_FeatureDBINITFlag = MTRUE;
  }

  if (m_i4ReadFeatureDbRes == MFALSE) {
    m_i4ReadFeatureDbRes = readAIFeatureDB(db);

    AI3A_LOG_IF(m_i4DgbLog, "read AI feature DB result:%d\n",
      m_i4ReadFeatureDbRes);

    if (m_i4ReadFeatureDbRes == MTRUE) {
      // P1GGM
      for (int entry = 0; entry < P1GGM_TBL_SIZE; entry++) {
        m_p1ggm_input.curve_param.enc_nvram_p1ggm[0][entry] =
          m_Featurebuff.gamma_group.gamma0[entry];
        m_p1ggm_input.curve_param.enc_nvram_p1ggm[1][entry] =
          m_Featurebuff.gamma_group.gamma1[entry];
      }
      m_p1ggm_input.tuning_param.mode = m_Featurebuff.misc_group.mode;
      m_p1ggm_input.tuning_param.low_contrast_thr =
          m_Featurebuff.misc_group.lowcontrastthr;
      for (int entry = 0; entry < P1GGM_CONTRAST_WEIGHTING_TBL_NUM; entry++) {
        m_p1ggm_input.tuning_param.tuning_lut.contrast_wt_tbl[entry] =
          m_Featurebuff.misc_group.contrastwttbl[entry];
      }
      for (int entry = 0; entry < P1GGM_LV_WEIGHTING_TBL_NUM; entry++) {
        m_p1ggm_input.tuning_param.tuning_lut.lv_wt_tbl[entry]=
          m_Featurebuff.misc_group.lvwttbl[entry];
      }
      m_p1ggm_input.tuning_param.tuning_smooth.enable =
          m_Featurebuff.misc_group.smoothenable;
      m_p1ggm_input.tuning_param.tuning_smooth.wait_ae_stable =
          m_Featurebuff.misc_group.waitaestable;
      m_p1ggm_input.tuning_param.tuning_smooth.speed =
          m_Featurebuff.misc_group.speed;
      m_p1ggm_input.tuning_param.tuning_flare.enable =
          m_Featurebuff.misc_group.flareenable;

      // SA
      aisa_thrd.enable = m_Featurebuff.aisegenable_group.enable;
      int32_t disable_4k60 = NSCam::Utils::Properties::property_get_int32
        ("vendor.debug.aisa.disable4K60", 0);
      AI3A_LOG_IF(m_i4DgbLog, "disable_4k60 (%d)", disable_4k60);
      if (disable_4k60) {
        if ((db.db_YUVSize == 1) && (db.db_FPS == 1)) {
          aisa_thrd.enable = 0;
          AI3A_LOG_IF(m_i4DgbLog, "disable aiseg in 4k60 by cmd\n");
        }
      }

      aisa_thrd.runtime_iso_thr = m_Featurebuff.aisegenable_group.isothr;
      aisa_thrd.runtime_cnt_thr = m_Featurebuff.aisegenable_group.countthr;
      aisa_thrd.pv_fps = NSCam::Utils::Properties::property_get_int32(
        "vendor.aisa.pvfps.enable", m_Featurebuff.aisegenable_group.pvfps);
      aisa_thrd.cap_fps = NSCam::Utils::Properties::property_get_int32(
        "vendor.aisa.capfps.enable", m_Featurebuff.aisegenable_group.capfps);
      aisa_thrd.slave_fps = NSCam::Utils::Properties::property_get_int32(
        "vendor.aisa.slavefps.enable", m_Featurebuff.misc_group.reserve2[0]);
      aisa_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aisa_thrd.pv_fps);
      aisa_thrd.modelname = m_Featurebuff.aisegenable_group.modelname;

      // GA
      aiga_thrd.enable = m_Featurebuff.aiawbenable_group.enable;
      aiga_thrd.runtime_iso_thr = m_Featurebuff.aiawbenable_group.isothr;
      aiga_thrd.runtime_cnt_thr = m_Featurebuff.aiawbenable_group.countthr;
      aiga_thrd.pv_fps = m_Featurebuff.aiawbenable_group.pvfps;
      aiga_thrd.cap_fps = m_Featurebuff.aiawbenable_group.capfps;
      aiga_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aiga_thrd.pv_fps);
      aiga_thrd.modelname = m_Featurebuff.aiawbenable_group.modelname;

      // FS
      aifs_thrd.enable = m_Featurebuff.aifsenable_group.enable;
      aifs_thrd.runtime_iso_thr = m_Featurebuff.aifsenable_group.isothr;
      aifs_thrd.runtime_cnt_thr = m_Featurebuff.aifsenable_group.countthr;
      aifs_thrd.pv_fps = m_Featurebuff.aifsenable_group.pvfps;
      aifs_thrd.cap_fps = m_Featurebuff.aifsenable_group.capfps;
      aifs_thrd.skipframe_ref = calSkipFrame(m_i4RealFPS, aifs_thrd.pv_fps);
      aifs_thrd.modelname = m_Featurebuff.aifsenable_group.modelname;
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
      // cache
      m_cache_fps = NSCam::Utils::Properties::property_get_int32(
        "vendor.aisa.cache_fps.enable", m_Featurebuff.misc_group.reserve1[0]);

      // db param
      m_rAIInfo.db_param = m_Featurebuff;

      // AISA capture
      aisa_cap.enable = m_Featurebuff.aisegenable_group.cap_en;
      aisa_cap.runtime_iso_thr = m_Featurebuff.aisegenable_group.cap_isothr;
      aisa_cap.modelname = m_Featurebuff.aisegenable_group.cap_modelname;

      // Sensor config
      for (int32_t idx = 0; idx < 28; idx++) {
        m_sensorcal[idx] = m_Featurebuff.aiawbenable_group.sensorcal[idx];
      }
    } else {
      AI3A_LOG_LV(AI3A_LOG_LV0, "[%d] read AI feature DB failed!\n",
        m_sensor_idx);
      aisa_thrd.enable = 0;
      aisa_thrd.runtime_iso_thr = 0;
      aisa_thrd.runtime_cnt_thr = 0;
      aiga_thrd.enable = 0;
      aiga_thrd.runtime_iso_thr = 0;
      aiga_thrd.runtime_cnt_thr = 0;
      aifs_thrd.enable = 0;
      aifs_thrd.runtime_iso_thr = 0;
      aifs_thrd.runtime_cnt_thr = 0;
      m_p1ggm_input = g_def_p1ggm_nvram;
    }
  }
  AI3A_LOG(
    "[%d][SEG] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d/slave %d) "
    "modelname(%d)"
    " [E2E] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d)"
    " [FS] en(%d) isoThr(%d) countThr(%d) fps(pv %d/cap %d)"
    " fd_num(%d) fd_range(%d)"
    " [AISA_CAP] en(%d) isoThr(%d) modelname(%d) [Cache] fps(%d)",
    m_sensor_idx,
    aisa_thrd.enable, aisa_thrd.runtime_iso_thr, aisa_thrd.runtime_cnt_thr,
    aisa_thrd.pv_fps, aisa_thrd.cap_fps, aisa_thrd.slave_fps,
    aisa_thrd.modelname,
    aiga_thrd.enable, aiga_thrd.runtime_iso_thr, aiga_thrd.runtime_cnt_thr,
    aiga_thrd.pv_fps, aiga_thrd.cap_fps,
    aifs_thrd.enable, aifs_thrd.runtime_iso_thr, aifs_thrd.runtime_cnt_thr,
    aifs_thrd.pv_fps, aifs_thrd.cap_fps,
    m_i4support_fd_num, m_i4support_fd_range,
    aisa_cap.enable, aisa_cap.runtime_iso_thr, aisa_cap.modelname, m_cache_fps);

  if (m_i4DbgCatEnable) {
    AI3A_LOG(
    "[CAT][AWB] sensor_index:%d enable:%d isoThr:%d countThr:%d "
    "fps_pv:%d fps_cap:%d modelname:%d "
    "cap_enable:%d cap_isoThr:%d cap_modelname:%d cache_fps:%d",
    m_sensor_idx,
    aisa_thrd.enable, aisa_thrd.runtime_iso_thr, aisa_thrd.runtime_cnt_thr,
    aisa_thrd.pv_fps, aisa_thrd.cap_fps, aisa_thrd.modelname,
    aisa_cap.enable, aisa_cap.runtime_iso_thr, aisa_cap.modelname, m_cache_fps);
  }

  if (m_i4ptr_log) {
    if (aisa_thrd.enable) {
      if (!((aisa_thrd.runtime_iso_thr > 0) &&
          (aisa_thrd.pv_fps > 0) &&
          (aisa_thrd.modelname > 0) &&
          (m_cache_fps > 0))) {
        CAM_ULOGM_ASSERT(false, "DB param is incorrect!");
      }
    }
    if (aisa_cap.enable) {
      if (!(aisa_cap.modelname > 0)) {
        CAM_ULOGM_ASSERT(false, "Capture DB param is incorrect!");
      }
    }
  }

  return true;
}

