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

#ifndef HW_CAMSYS_CAM_CTRL_INCLUDING_UNITIZATION_H_
#define HW_CAMSYS_CAM_CTRL_INCLUDING_UNITIZATION_H_

#include <memory>

#include "../Including/Common.h"
#include "../Including/Configure.h"
#include "../Including/Definition.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
using mtk::hal3a::mtk_camsys_info;
using mtk::hal3a::v1_0::mtk_hal3a_config;
using mtk::hal3a::v1_0::mtk_hal3a_initial_info;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_sof_info;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;
//
using NSCam::camsys::camcoordinator::ICamCoordinatorAgent;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// the macro with source-code defined variable/member
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
#ifdef FL
#undef FL
#endif
#define FL(n)                                                          \
  if (mLog.Lv >= 2) {                                                  \
    char str[16] = {0};                                                \
    if (n == 1)                                                        \
      str[0] = '+';                                                    \
    else if (n == 0)                                                   \
      str[0] = '-';                                                    \
    else                                                               \
      snprintf(str, sizeof(str), "%d", n);                             \
    MY_LOGD("[%s#%d] " CC_FMT "<%s>", __FE__, __LINE__, mLog.Id, str); \
  }

#ifdef LL0
#undef LL0
#endif
#define LL0(...) LL_0(mLog.Lv, mLog.Id, __VA_ARGS__);

#ifdef LL1
#undef LL1
#endif
#define LL1(...) LL_1(mLog.Lv, mLog.Id, __VA_ARGS__);

#ifdef LL2
#undef LL2
#endif
#define LL2(...) LL_2(mLog.Lv, mLog.Id, __VA_ARGS__);

#ifdef LL3
#undef LL3
#endif
#define LL3(...) LL_3(mLog.Lv, mLog.Id, __VA_ARGS__);

#ifdef FL_I
#undef FL_I
#endif
#define FL_I FL(1)
//
#ifdef FL_O
#undef FL_O
#endif
#define FL_O FL(0)

/******************************************************************************
 *
 ******************************************************************************/
#ifdef BUILD_USR
#undef BUILD_USR
#endif
#define BUILD_USR (mLog.Lv == LOG_LV0)  // (!(BUILD_DEV))

#ifdef BUILD_DEV
#undef BUILD_DEV
#endif
#define BUILD_DEV (mLog.Lv > LOG_LV0)  // (!(BUILD_USR))

/******************************************************************************
 *
 ******************************************************************************/
#ifdef SHOW_LOG_INFO
#undef SHOW_LOG_INFO
#endif
#define SHOW_LOG_INFO LL("SHOW_LOG_INFO-[Id:%d][Lv:%d]", mLog.Id, mLog.Lv);

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CAM_TRACE_SF_LV_BEGIN
#undef CAM_TRACE_SF_LV_BEGIN
#endif  // Cam-Trace with sensorId format - Begin
#define CAM_TRACE_SF_LV_BEGIN(lv, name, info, sensorId)                        \
  {                                                                            \
    CAM_ULOGM_DTAG_BEGIN(((lv > 0) && CAM_TRACE_ENABLED()),                    \
                         "Cam::%d@"                                            \
                         "%s[%d]|Ix:%" PRIx64 " Id:%" PRId64 " PFX:%d REQ:%d", \
                         sensorId, name, (mLog.Id), ((int64_t)(info)),         \
                         ((int64_t)(info)), JOB2PFX((int64_t)(info)),          \
                         JOB2REQ((int64_t)(info)))
#ifdef CAM_TRACE_SF_LV_END
#undef CAM_TRACE_SF_LV_END
#endif  // Cam-Trace with sensorId format - End
#define CAM_TRACE_SF_LV_END() \
  CAM_ULOGM_DTAG_END()    \
  }

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CAM_TRACE_F_BEGIN
#undef CAM_TRACE_F_BEGIN
#endif  // Cam-Trace with format - Begin
#define CAM_TRACE_F_BEGIN(lv, name, info)                                      \
  {                                                                            \
    int64_t _info = static_cast<int64_t>(info);                                \
    LL_AS((mLog.Lv > lv), mLog.Id,                                             \
          "[SYS_TAG] <%s[%d]>(Ix:%" PRIx64 " Id:%" PRId64 " H32:%d L32:%d)",   \
          name, mLog.Id, (_info), (_info),                                     \
          JOB2PFX(_info), JOB2REQ(_info));                                     \
    CAM_ULOGM_DTAG_BEGIN(((mLog.Lv >= lv) && CAM_TRACE_ENABLED()),             \
                         "%s[%d]|Ix:%" PRIx64 " Id:%" PRId64 " PFX:%d REQ:%d", \
                         name, (mLog.Id), (_info),                             \
                         (_info), JOB2PFX(_info),                              \
                         JOB2REQ(_info))
#ifdef CAM_TRACE_F_END
#undef CAM_TRACE_F_END
#endif  // Cam-Trace with format - End
#define CAM_TRACE_F_END() \
  CAM_ULOGM_DTAG_END()    \
  }

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CAM_TRACE_F_LV_BEGIN
#undef CAM_TRACE_F_LV_BEGIN
#endif  // Cam-Trace with format - Begin
#define CAM_TRACE_F_LV_BEGIN(lv, name, info)                                   \
  {                                                                            \
    CAM_ULOGM_DTAG_BEGIN(((lv > 0) && CAM_TRACE_ENABLED()),             \
                         "%s[%d]|Ix:%" PRIx64 " Id:%" PRId64 " PFX:%d REQ:%d", \
                         name, (mLog.Id), ((int64_t)(info)),                   \
                         ((int64_t)(info)), JOB2PFX((int64_t)(info)),          \
                         JOB2REQ((int64_t)(info)))
#ifdef CAM_TRACE_F_LV_END
#undef CAM_TRACE_F_LV_END
#endif  // Cam-Trace with format - End
#define CAM_TRACE_F_LV_END() \
  CAM_ULOGM_DTAG_END()    \
  }

/******************************************************************************
 *
 ******************************************************************************/

#ifdef CAM_TRACE_F_ASYNC_BEGIN
#undef CAM_TRACE_F_ASYNC_BEGIN
#endif  // Cam-Trace with format - Begin
#define CAM_TRACE_F_ASYNC_BEGIN(lv, fmt, arg...)               \
  if ((mLog.Lv >= lv) && CAM_TRACE_ENABLED()) {                \
    char buf[256] = {0};                                       \
    if (snprintf(buf, sizeof(buf), fmt, ##arg) >= 0) {         \
      CAM_TRACE_ASYNC_BEGIN(buf, 0);                           \
    }                                                          \
  }

#ifdef CAM_TRACE_F_ASYNC_END
#undef CAM_TRACE_F_ASYNC_END
#endif  // Cam-Trace with format - End
#define CAM_TRACE_F_ASYNC_END(lv, fmt, arg...)                 \
  if ((mLog.Lv >= lv) && CAM_TRACE_ENABLED()) {                \
    char buf[256] = {0};                                       \
    if (snprintf(buf, sizeof(buf), fmt, ##arg) >= 0) {         \
      CAM_TRACE_ASYNC_END(buf, 0);                             \
    }                                                          \
  }

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CAM_TRACE_F
#undef CAM_TRACE_F
#endif
#define CAM_TRACE_F(name)         \
  if (CAM_TRACE_ENABLED()) {      \
    CAM_ULOGM_TAGLIFE(name);      \
  }

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CAM_TRACE_F_LV
#undef CAM_TRACE_F_LV
#endif
#define CAM_TRACE_F_LV(lv, name)          \
  if (lv > 0 && CAM_TRACE_ENABLED()) {    \
    CAM_ULOGM_TAGLIFE(name);              \
  }

/******************************************************************************
 *
 ******************************************************************************/
#undef CAM_DIFF_US
#define CAM_DIFF_US(BgnTv, EndTv)                            \
  (int64_t)(((EndTv.tv_sec * (1000000LL)) + EndTv.tv_usec) - \
            ((BgnTv.tv_sec * (1000000LL)) + BgnTv.tv_usec))

/******************************************************************************
 *
 ******************************************************************************/
#undef CAM_CHECK_FPS
#if 1  // print FPS
#define CAM_CHECK_FPS(str)                                                  \
  if (mLog.Lv >= LOG_LV1) {                                                 \
    static struct timeval bgnTv;                                            \
    static struct timeval endTv;                                            \
    static int64_t check_count = 0;                                         \
    static int64_t const cal_cnt = 30;                                      \
    check_count++;                                                          \
    if (check_count == cal_cnt) {                                           \
      gettimeofday(&(endTv), NULL);                                         \
      const int64_t one_sec_in_us = (1000000LL);                            \
      const int64_t percentage = (100LL);                                   \
      int64_t diff_us = CAM_DIFF_US(bgnTv, endTv);                          \
      int64_t fps_100 = (one_sec_in_us * percentage * cal_cnt) / diff_us;   \
      int32_t fps_i = (int32_t)(fps_100 / percentage);                      \
      int32_t fps_p = (int32_t)(fps_100 % percentage);                      \
      LL_1(mLog.Lv, mLog.Id, " [CHECK::FPS::%s]  ( %d.%02d /second )", str, \
           fps_i, fps_p);                                                   \
    }                                                                       \
    if (check_count > cal_cnt) {                                            \
      gettimeofday(&(bgnTv), NULL);                                         \
      check_count = 0;                                                      \
    }                                                                       \
  }
#else
#define CAM_CHECK_FPS(str) \
  {}
#endif

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// the general type define
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
typedef mcam::IImageBuffer CamImgBuf;
//
typedef pipemgr::isp7::mtk_sensor_driver_control SensorDrvCtrl;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
typedef struct LogInfo_t final {
  struct Opt {
    bool logd_en = false;
    bool log_deckey_en = false;
    uint32_t MetaLog = LOG_META_DEF_VAL;
    uint32_t StreamCtrl = CC_CMD_VAR_AVAILABLE_STREAMS;
    bool batchLogEn = true;
  };
  int32_t Lv = LOG_LV_DEF_VAL;
  int32_t Id = LOG_ID_DEF_VAL;
  std::shared_ptr<Opt> opt = nullptr;
  LogInfo_t() : Lv(LOG_LV_DEF_VAL), Id(LOG_ID_DEF_VAL) {}
  ~LogInfo_t() = default;
} LogInfo;

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_INCLUDING_UNITIZATION_H_
