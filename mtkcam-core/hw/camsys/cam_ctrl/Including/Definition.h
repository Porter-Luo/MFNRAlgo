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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef HW_CAMSYS_CAM_CTRL_INCLUDING_DEFINITION_H_
#define HW_CAMSYS_CAM_CTRL_INCLUDING_DEFINITION_H_

#include "../Including/Common.h"
#include "../Including/Configure.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
#ifndef _CAM_ULOG_DECLARE_MODULE_ID__MOD_CAMCTRL__H_
#define _CAM_ULOG_DECLARE_MODULE_ID__MOD_CAMCTRL__H_
CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMCTRL_BASIC);
#endif

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CC_STR
#undef CC_STR
#endif
#define CC_STR "[CC::_]"
#ifdef CC_FMT
#undef CC_FMT
#endif
#define CC_FMT "[CC::%d] "

/******************************************************************************
 *
 ******************************************************************************/
#undef MY_LOGV
#undef MY_LOGD
#undef MY_LOG_DECKEY
#undef MY_LOGI
#undef MY_LOGW
#undef MY_LOGE
#undef MY_LOGA
#undef MY_LOGF
//
#undef MY_LOGV_IF
#undef MY_LOGD_IF
#undef MY_LOG_DECKEY_IF
#undef MY_LOGI_IF
#undef MY_LOGW_IF
#undef MY_LOGE_IF
#undef MY_LOGA_IF
#undef MY_LOGF_IF
//
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOG_DECKEY(fmt, arg...) \
  CAM_ULOGM_DECKEY("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(cond, fmt, arg...) \
  CAM_ULOGM_ASSERT(cond, "[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOG_DECKEY_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOG_DECKEY(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define QUERY_LOG_EN(debugLv, enable)                             \
  do {                                                            \
    enable = NSCam::Utils::ULog::isULogDetailsEnabled(            \
        NSCam::Utils::ULog::debugLv);                             \
  } while (0)

#define QUERY_MODULE_LOG_EN(debugLv, enable)                      \
  do {                                                            \
    NSCam::Utils::ULog::ModuleId _uModuleId =                     \
        NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID);    \
    enable = NSCam::Utils::ULog::isULogDetailsEnabled(            \
        _uModuleId, NSCam::Utils::ULog::debugLv);                 \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
enum LOG_LEVEL : int32_t {
  LOG_LV0 = 0,
  LOG_LV1,
  LOG_LV2,
  LOG_LV3,
};

/******************************************************************************
 *
 ******************************************************************************/
#ifdef LOG_LV_DEF_VAL
#undef LOG_LV_DEF_VAL
#endif
#define LOG_LV_DEF_VAL ((int32_t)(CC_CMD_VAL_SET_LOG_LEVEL))

#ifdef LOG_ID_DEF_VAL
#undef LOG_ID_DEF_VAL
#endif
#define LOG_ID_DEF_VAL ((int32_t)(-1))

#ifdef LOG_META_DEF_VAL
#undef LOG_META_DEF_VAL
#endif
#define LOG_META_DEF_VAL ((uint32_t)(CC_CMD_VAR_ENABLE_LOG_META))

/******************************************************************************
 *
 ******************************************************************************/
#ifdef __FE__
#undef __FE__
#endif
#define __FE__ \
  strrchr(__FILE__, '/') ? (strrchr(__FILE__, '/') + 1) : (__FILE__)

#ifdef LLL
#undef LLL
#endif
#define LLL(id, fmt, arg...)                                     \
  do {                                                           \
    MY_LOGD("[%s#%d] " CC_FMT fmt, __FE__, __LINE__, id, ##arg); \
  } while (0)

#ifdef LL
#undef LL
#endif
#define LL(arg...)              \
  do {                          \
    LLL(LOG_ID_DEF_VAL, ##arg); \
  } while (0)

#ifdef LL_AS
#undef LL_AS
#endif
#define LL_AS(cond, ...) \
  if ((cond))            \
    LLL(__VA_ARGS__);

#ifdef LL_0
#undef LL_0
#endif
#define LL_0(lv, id, ...) LL_AS(((lv) >= LOG_LV0), id, __VA_ARGS__);

#ifdef LL_1
#undef LL_1
#endif
#define LL_1(lv, id, ...) LL_AS(((lv) >= LOG_LV1), id, __VA_ARGS__);

#ifdef LL_2
#undef LL_2
#endif
#define LL_2(lv, id, ...) LL_AS(((lv) >= LOG_LV2), id, __VA_ARGS__);

#ifdef LL_3
#undef LL_3
#endif
#define LL_3(lv, id, ...) LL_AS(((lv) >= LOG_LV3), id, __VA_ARGS__);

/******************************************************************************
 *
 ******************************************************************************/
#ifdef RET_VOID
#undef RET_VOID
#endif
#define RET_VOID /* return void */

#ifdef FTL_RET /* fatal and return */
#undef FTL_RET
#endif
#define FTL_RET(ret)                                           \
  {                                                            \
    LL("[ERR-return]");                                        \
    MY_LOGF("[FATAL][%s#%d][%s]", __FE__, __LINE__, __FILE__); \
    return ret;                                                \
  };

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CAMCTRL_LIKELY
#undef CAMCTRL_LIKELY
#endif
#define CAMCTRL_LIKELY(exp) (__builtin_expect(!!(exp), 1))

#ifdef CAMCTRL_UNLIKELY
#undef CAMCTRL_UNLIKELY
#endif
#define CAMCTRL_UNLIKELY(exp) (__builtin_expect(!!(exp), 0))

//

#ifdef L_if
#undef L_if
#endif
#define L_if(exp) if (CAMCTRL_LIKELY(exp))

#ifdef U_if
#undef U_if
#endif
#define U_if(exp) if (CAMCTRL_UNLIKELY(exp))

/******************************************************************************
 *
 ******************************************************************************/
#if 0
#ifdef CAMCTRL_TEST_SLEEP
#undef CAMCTRL_TEST_SLEEP
#endif
#define CAMCTRL_TEST_SLEEP(str, ms) \
  { usleep((ms)*1000); };
#else
#ifdef CAMCTRL_TEST_SLEEP
#undef CAMCTRL_TEST_SLEEP
#endif
#define CAMCTRL_TEST_SLEEP(str, num, ms)                               \
  {                                                                    \
    MY_LOGD("%s-<%s>(%d) TEST_SLEEP(%dms) +++", CC_STR, str, num, ms); \
    usleep(ms * 1000);                                                 \
    MY_LOGD("%s-<%s>(%d) TEST_SLEEP(%dms) ---", CC_STR, str, num, ms); \
  };
#endif

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
typedef int64_t jobid_t;

enum JOB_ID_DEF : jobid_t {
  JOB_ID_UNDEF = ((jobid_t)(-1)),
};

enum REQ_FD_DEF : int32_t {
  REQ_FD_UNDEF = ((int32_t)(-1)),
};

/******************************************************************************
 *
 ******************************************************************************/
#ifdef REQ_NUM_BIT
#undef REQ_NUM_BIT
#endif
#define REQ_NUM_BIT ((jobid_t)(0x00000000FFFFFFFF))

#ifdef JOB2REQ
#undef JOB2REQ
#endif
#define JOB2REQ(j64) ((int32_t)(REQ_NUM_BIT & (j64)))

#ifdef PFX_NUM_BIT
#undef PFX_NUM_BIT
#endif
#define PFX_NUM_BIT ((jobid_t)(0xFFFFFFFF00000000))

#ifdef JOB2PFX
#undef JOB2PFX
#endif
#define JOB2PFX(j64) ((int32_t)((PFX_NUM_BIT & (j64)) >> 32))

#ifdef JOB_PARTIAL_BIT
#undef JOB_PARTIAL_BIT
#endif
#define JOB_PARTIAL_BIT ((jobid_t)(0x00000000FFFFFFFF))

#ifdef REQ2JOB
#undef REQ2JOB
#endif
#define REQ2JOB(r32) ((jobid_t)(JOB_PARTIAL_BIT & (r32)))

#ifdef PFX2JOB
#undef PFX2JOB
#endif
#define PFX2JOB(p32) ((jobid_t)((JOB_PARTIAL_BIT & (p32)) << 32))

enum JOB_NUM_DEF : int32_t {
  REQ_NUM_UNDEF = REQ_ID_UNDEF,
  PAD_NUM_VALUE = REQ_ID_UNDEF,
  //
  PFX_NUM_UNDEF = ((int32_t)(-1)),
  SOF_IDX_UNDEF = PFX_NUM_UNDEF,
  ALT_IDX_UNDEF = PFX_NUM_UNDEF,
};

#define P64_STR "(x%" PRIx64 "=%" PRId64 ")"
#define P64_NUM(i64) ((int64_t)(i64)), ((int64_t)(i64))
#define JID_STR " JID" P64_STR "(%d|%d) "
#define JID_NUM(j64) P64_NUM(j64), JOB2PFX(j64), JOB2REQ(j64)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define SignalMessageReserved_Invalid (0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define REQ_ID32(i64) ((int32_t)(0x00000000FFFFFFFF & (i64)))

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum CAM_THD_NICE_VALUE {
  CAM_NV_EVTLOOP = NICE_CAMERA_P1_DEQUE,
  CAM_NV_READOUT = NICE_CAMERA_P1_DEQUE,
  CAM_NV_BUF_CREATION = 4,  // background priority
};

enum CAM_EVT {
  CAM_EVT_SOF = 0,
  CAM_EVT_READY,
  CAM_EVT_STTRTN,
  //
  CAM_EVT_MAX,
  CAM_EVT_EXIT = CAM_EVT_MAX
};

enum CAM_CASE {
  CAM_CASE_DEF = 0,  // default
  CAM_CASE_PASSIVE,  // passive-mode
  //
  CAM_CASE_MAX
};

enum CAM_BUF : uint32_t {  // camera buffer for some specific purposes
  CAM_BUF_1ST = 0,
  CAM_BUF_CFG = CAM_BUF_1ST,
  CAM_BUF_META0,
  CAM_BUF_META1,
  CAM_BUF_AIAWB,
  CAM_BUF_METASV0,
  CAM_BUF_RAWI,
  CAM_BUF_MRAW_META0,
  CAM_BUF_MRAW_CFG,
  CAM_BUF_RAW_EXT,
  CAM_BUF_EXT_META0,
  CAM_BUF_IMGO,
  //
  CAM_BUF_NUM  // 24-bit reserved
};
static_assert(CAM_BUF_NUM <= 24, "CAM_BUF_NUM > 24");

enum BUF_STATE : uint32_t {  // buffer used in those stage
  CAM_BUF_CAMCTRL,
  CAM_BUF_ISPHAL,
  CAM_BUF_AAAHAL,
  CAM_BUF_P1DRV
};

static const char *ENUM_BUF_STR[] = {
  // "CAM_BUF_1ST",
  "CFG",
  "META0",
  "META1",
  "AIAWB",
  "METASV0",
  "RAWI",
  "MRAW_META0",
  "MRAW_CFG",
  "RAW_EXT",
  "EXT_META0",
  "IMGO",
  //
  "CAM_BUF_NUM"  // 24-bit reserved
};

static const char *ENUM_STATE_STR[] = {
  "CamCtrl",
  "IspHal",
  "AaaHal",
  "P1Drv"
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum LOG_META_CTRL : uint32_t {      // control metadata dump
  LOG_META_CTRL_START = 0xF0000000,  // control bit start with 0xF
  LOG_META_CTRL_PRINTALL_ONE_PER_LINE = 0xFFFFFFFD,
  LOG_META_CTRL_PRINTALL = 0xFFFFFFFE,
  LOG_META_CTRL_OFF = 0xFFFFFFFF
};

#ifdef LOG_META_PRINT_ALL
#undef LOG_META_PRINT_ALL
#endif
#define LOG_META_PRINT_ALL(tag) \
  (tag == LOG_META_CTRL_PRINTALL_ONE_PER_LINE || tag == LOG_META_CTRL_PRINTALL)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum class BufAtt : uint32_t {  // Buffer-Attribute for each CAM_BUF
  Off = 0x0,                    // CAM_BUF off
  On = 0x1,                     // CAM_BUF on
  Secure = 0x2,                 // buffer is secure or not
  FromUser = 0x4,               // buffer is provided from user
  NeedHold = 0x8,               // buffer need to hold for a while
  //
  Group_Aaa = 0x10,  // grouping, passing to AAA while done
  Group_Aiseg = 0x20,  // grouping, passing to Aiseg while done
  //
  Group_Enq = 0x100,  // grouping, buffer-acquiring for getSetting/getTuning
  //
  All = 0xFFFFFFFF  // all characteristics
};

enum class QueType : int32_t {
  Unknown = 0,
  Prepare,
  Process,
  Readout,
  Abandon
};

enum class JobReadyCondition : uint32_t {
  Non = 0x0,
  Buf = 0x1,
  Isp = 0x2,
  Aaa = 0x4,
  Aaa_Notify = 0x8,
  //
  All = 0xFFFFFFFF  // all conditions
};

enum class CamBufOutState : uint32_t {
  undefined = (0x0),
  buf_field = (0x00FFFFFF),  // for CAM_BUF_NUM in 24-bit
  ready_bit = (0x01000000),  // for CAM_BUF_NUM in 24-bit
  ready_all_bit = (0x03000000),  // for CAM_BUF_NUM in 24-bit
  find_fail = (0xFF000000),
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef CAM_ALIGN_UPPER
#undef CAM_ALIGN_UPPER
#endif
#define CAM_ALIGN_UPPER(n, a) (((n) + ((typeof(n))(a)-1)) & ~((typeof(n))(a)-1))

#ifdef CAM_ALIGN_LOWER
#undef CAM_ALIGN_LOWER
#endif
#define CAM_ALIGN_LOWER(n, a) ((n) & ~((typeof(n))(a)-1))

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef CAM_BIT
#undef CAM_BIT
#endif
#define CAM_BIT(bit_set, has_bit)                                             \
  (((((uint32_t)(bit_set)) & ((uint32_t)(has_bit))) == ((uint32_t)(has_bit))) \
       ? (true)                                                               \
       : (false))

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef CAM_PIPE_NODE_ID_UNDEF
#undef CAM_PIPE_NODE_ID_UNDEF
#endif
#define CAM_PIPE_NODE_ID_UNDEF (-1)

#ifdef CAM_PRIVATE_DMA_ID_UNDEF
#undef CAM_PRIVATE_DMA_ID_UNDEF
#endif
#define CAM_PRIVATE_DMA_ID_UNDEF (-1)

#ifdef CAM_BUF_DEF_DEPTH
#undef CAM_BUF_DEF_DEPTH
#endif
#define CAM_BUF_DEF_DEPTH (8)

#ifdef CAM_BUF_DEF_NUM
#undef CAM_BUF_DEF_NUM
#endif
#define CAM_BUF_DEF_NUM (8)

#ifdef RAWI_BUF_USAGE
#undef RAWI_BUF_USAGE
#endif
#define RAWI_BUF_USAGE                                                       \
  ((mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN | \
    mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE))

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum CCRES : int32_t {  // Cam-Ctrl-RESult code
  CCRES_OK = ((int32_t)(0)),
  CCRES_NG = ((int32_t)(-1)),
  CCRES_DEQ_AGAIN = ((int32_t)(-EAGAIN)),
  CCRES_DRV_OK = ((int32_t)(NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR)),
  CCRES_NO_PIPESTEAM =
      ((int32_t)(NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_OPERATION)),
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum EXE_ATTR : int64_t {
  EXE_ATTR_TYPE_REQ = ((int64_t)(0x1000000)),
  EXE_ATTR_TYPE_BUF = ((int64_t)(0x2000000)),
  //
  EXE_ATTR_MODULE_DRV = ((int64_t)(0x10000)),
  EXE_ATTR_MODULE_AAA = ((int64_t)(0x20000)),
  EXE_ATTR_MODULE_NDD = ((int64_t)(0x30000)),
  //
  EXE_ATTR_ID_BIT = ((int64_t)(0x000000000000FFFF)),
  //
  EXE_ATTR_ALL = ((int64_t)(0xFFFFFFFFFFFFFFFF))
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define CAMSYS_TB_DEF_KEY "PipelineNode=P1Node"
#define CAMSYS_TB_EXT_KEY "CAMSYS"
//
#define CAMSYS_TB_EXT_KEY_HAL_ISP "CAMSYS=HAL_ISP"
#define CAMSYS_TB_EXT_KEY_HAL_AAA "CAMSYS=HAL_3A"
#define CAMSYS_TB_EXT_KEY_CAMCTRL "CAMSYS=CAMCTRL"
#define CAMSYS_TB_EXT_KEY_REQ_REG "CAMSYS=RequestRegulator"
#define CAMSYS_TB_EXT_KEY_TBD "ENQ_NOT_RET"
//
#define CAMSYS_TB_QUICK_MS (2000)
//

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef LOG_TAG_ENQ
#undef LOG_TAG_ENQ
#endif
#define LOG_TAG_ENQ "Check::PipeJob::ENQ"

#ifdef LOG_TAG_DEQ
#undef LOG_TAG_DEQ
#endif
#define LOG_TAG_DEQ "Check::PipeJob::DEQ"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum EnabledStreams : uint32_t {
  IMGO = 0,
  YUVOR1,
  YUVOR2,
  ME,
  YUVOR3,
  FD,
  YUVOR4,
};
};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_INCLUDING_DEFINITION_H_
