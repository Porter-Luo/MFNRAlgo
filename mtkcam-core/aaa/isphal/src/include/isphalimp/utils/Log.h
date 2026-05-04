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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_LOG_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_LOG_H_

// #define LOG_TAG "HalIsp"

#include <mtkcam-interfaces/def/PriorityDefs.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

// ScenarioRecorder
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

#include <cstdio>

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_REQUEST);

#define MTKISPHAL_LOG_LINE_CNT (1024)

#define HALISP_LOG_DEFAULT (1 << 0)
#define HALISP_LOG_SET_P1 (1 << 1)
#define HALISP_LOG_SETBUF_P1 (1 << 2)
#define HALISP_LOG_SET_P2 (1 << 3)
#define HALISP_LOG_SETPARAM_P2 (1 << 4)
#define HALISP_LOG_GET_P1 (1 << 5)
#define HALISP_LOG_GET_P2 (1 << 6)
#define HALISP_LOG_CONVERT_P2 (1 << 7)
#define HALISP_LOG_SET_FD (1 << 8)
#define HALISP_LOG_GET_META (1 << 9)
#define HALISP_LOG_COMMON (1 << 10)

#define MTKISPHAL_LOGD(FMT, ARG...)               \
  do {                                            \
    CAM_ULOGMD("[%s] " FMT, __FUNCTION__, ##ARG); \
  } while (0)

#define MTKISPHAL_LOGP(FMT, ARG...) \
  do {                              \
    CAM_ULOGMD("" FMT, ##ARG);      \
  } while (0)

#define MTKISPHAL_LOGW(FMT, ARG...)                       \
  do {                                                    \
    CAM_ULOGMW("[%s] warning:" FMT, __FUNCTION__, ##ARG); \
  } while (0)

#define MTKISPHAL_LOGE(FMT, ARG...)                       \
  do {                                                    \
    CAM_ULOGME("[%s] error : " FMT, __FUNCTION__, ##ARG); \
  } while (0)

#define MTKISPHAL_LOGD_IF(EN, FMT, ARG...)         \
  do {                                             \
    if (EN) {                                      \
      CAM_ULOGMD("[%s]" FMT, __FUNCTION__, ##ARG); \
    }                                              \
  } while (0)

#define INTER_LOGD(FMT, ARG...)                   \
  do {                                            \
    CAM_ULOGMD("[%s] " FMT, __FUNCTION__, ##ARG); \
  } while (0)

#define INTER_LOGW(FMT, ARG...)                           \
  do {                                                    \
    CAM_ULOGMW("[%s] warning:" FMT, __FUNCTION__, ##ARG); \
  } while (0)

#define INTER_LOGE(FMT, ARG...)                           \
  do {                                                    \
    CAM_ULOGME("[%s] error : " FMT, __FUNCTION__, ##ARG); \
  } while (0)

#define CAM_TOP_CONTROL_LOG(MOD_NAME, FMT, ARG...)                             \
  do {                                                                         \
    if (debug_flag & MTK_ISP_PERFRAME_LOG) {                                   \
      CAM_ULOGMD(                                                              \
          "[FrameNo:%d][SenorIdx:%d][UserId:%#lx][Stage:%d(%s)]"               \
          "[MOD:%s] Final(%d) " FMT,                                           \
          static_cast<uint32_t>(ctrl->base->u8Id), BaseClass::getSensorIdx(),  \
          BaseClass::getUserId(), ctrl->base->rMapping_Info.eStage,            \
          Stage_str[ctrl->base->rMapping_Info.eStage].c_str(), MOD_NAME,       \
          BaseClass::isEnable(ctrl), ##ARG);                                   \
    }                                                                          \
    if (ctrl->base->sr_para.enable && (debug_flag & MTK_ISP_PERFRAME_LOG)) {   \
      char _buffer[MTKISPHAL_LOG_LINE_CNT];                                    \
      size_t _contentLen =                                                     \
          ::snprintf(_buffer, sizeof(_buffer), "[%s] Final(%d) " FMT,          \
                     MOD_NAME, BaseClass::isEnable(ctrl), ##ARG);              \
      if (_contentLen > 0) {                                                   \
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance() \
            ->submitDecisionRecord(ctrl->base->sr_para.pHalMeta,               \
                                   ctrl->base->sr_para.decision_param,         \
                                   _buffer);                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

#define CAM_TOP_CONTROL_LOG_V4(MOD_NAME, FMT, ARG...)                          \
  do {                                                                         \
    if (debug_flag & MTK_ISP_PERFRAME_LOG) {                                   \
      CAM_ULOGMD(                                                              \
          "[FrameNo:%d][SenorIdx:%d][UserId:%#lx][Stage:%d(%s)]"               \
          "[MOD:%s] Final(%d) " FMT,                                           \
          static_cast<uint32_t>(ctrl->base->u8Id), BaseClass::getSensorIdx(),  \
          BaseClass::getUserId(),                                              \
          ctrl->base->rMapping_Info_with_sys_info.mapping_info.eStage,         \
          Stage_str[ctrl->base->rMapping_Info_with_sys_info.mapping_info       \
                        .eStage]                                               \
              .c_str(),                                                        \
          MOD_NAME, BaseClass::isEnable(ctrl), ##ARG);                         \
    }                                                                          \
    if (ctrl->base->sr_para.enable && (debug_flag & MTK_ISP_PERFRAME_LOG)) {   \
      char _buffer[MTKISPHAL_LOG_LINE_CNT];                                    \
      size_t _contentLen =                                                     \
          ::snprintf(_buffer, sizeof(_buffer), "[%s] Final(%d) " FMT,          \
                     MOD_NAME, BaseClass::isEnable(ctrl), ##ARG);              \
      if (_contentLen > 0) {                                                   \
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance() \
            ->submitDecisionRecord(ctrl->base->sr_para.pHalMeta,               \
                                   ctrl->base->sr_para.decision_param,         \
                                   _buffer);                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

#define IMG_TOP_CONTROL_LOG(MOD_NAME, FMT, ARG...)                             \
  do {                                                                         \
    if (debug_flag & MTK_ISP_PERFRAME_LOG) {                                   \
      CAM_ULOGMD(                                                              \
          "[FrameNo:%d][SenorIdx:%d][UserId:%#lx][Stage:%d(%s)]"               \
          "[MOD:%s] Final(%d) " FMT,                                           \
          static_cast<uint32_t>(ctrl->base->u8Id), BaseClass::getSensorIdx(),  \
          BaseClass::getUserId(), ctrl->base_imgsys->rMapping_Info.eStage,     \
          Stage_str[ctrl->base_imgsys->rMapping_Info.eStage].c_str(),          \
          MOD_NAME, BaseClass::isEnable(ctrl), ##ARG);                         \
    }                                                                          \
    if (ctrl->base_imgsys->sr_para.enable &&                                   \
        (debug_flag & MTK_ISP_PERFRAME_LOG)) {                                 \
      char _buffer[MTKISPHAL_LOG_LINE_CNT];                                    \
      size_t _contentLen =                                                     \
          ::snprintf(_buffer, sizeof(_buffer), "[%s] Final(%d) " FMT,          \
                     MOD_NAME, BaseClass::isEnable(ctrl), ##ARG);              \
      if (_contentLen > 0) {                                                   \
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance() \
            ->submitDecisionRecord(ctrl->base_imgsys->sr_para.pHalMeta,        \
                                   ctrl->base_imgsys->sr_para.decision_param,  \
                                   _buffer);                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

#define IMG_TOP_CONTROL_LOG_SUBMODULE(MOD_NAME, SUBMODULE_IDX, FMT, ARG...)    \
  do {                                                                         \
    if (debug_flag & MTK_ISP_PERFRAME_LOG) {                                   \
      CAM_ULOGMD("[FrameNo:%d][SenorId:%d][%s] Final(%d) " FMT,                \
                 static_cast<uint32_t>(ctrl->base->u8Id),                      \
                 BaseClass::getSensorIdx(),                                    \
                 MOD_NAME, BaseClass::isEnable(ctrl, SUBMODULE_IDX), ##ARG);   \
    }                                                                          \
    if (ctrl->base_imgsys->sr_para.enable) {                                   \
      char _buffer[1024];                                                      \
      size_t _contentLen = ::snprintf(_buffer, sizeof(_buffer),                \
                                      "[%s] Final(%d) " FMT, MOD_NAME,         \
                                      BaseClass::isEnable(ctrl,                \
                                        SUBMODULE_IDX), ##ARG);                \
      if (_contentLen > 0) {                                                   \
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance() \
            ->submitDecisionRecord(ctrl->base_imgsys->sr_para.pHalMeta,        \
                      ctrl->base_imgsys->sr_para.decision_param, _buffer);     \
      }                                                                        \
    }                                                                          \
  } while (0)

#define IMG_TOP_CONTROL_LOG_V4(MOD_NAME, FMT, ARG...)                          \
  do {                                                                         \
    if (debug_flag & MTK_ISP_PERFRAME_LOG) {                                   \
      CAM_ULOGMD(                                                              \
          "[FrameNo:%d][SenorIdx:%d][UserId:%#lx][Stage:%d(%s)]"               \
          "[MOD:%s] Final(%d) " FMT,                                           \
          static_cast<uint32_t>(ctrl->base->u8Id), BaseClass::getSensorIdx(),  \
          BaseClass::getUserId(),                                              \
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,  \
          Stage_str[ctrl->base_imgsys->rMapping_Info_with_sys_info             \
                        .mapping_info.eStage]                                  \
              .c_str(),                                                        \
          MOD_NAME, BaseClass::isEnable(ctrl), ##ARG);                         \
    }                                                                          \
    if (ctrl->base_imgsys->sr_para.enable &&                                   \
        (debug_flag & MTK_ISP_PERFRAME_LOG)) {                                 \
      char _buffer[MTKISPHAL_LOG_LINE_CNT];                                    \
      size_t _contentLen =                                                     \
          ::snprintf(_buffer, sizeof(_buffer), "[%s] Final(%d) " FMT,          \
                     MOD_NAME, BaseClass::isEnable(ctrl), ##ARG);              \
      if (_contentLen > 0) {                                                   \
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance() \
            ->submitDecisionRecord(ctrl->base_imgsys->sr_para.pHalMeta,        \
                                   ctrl->base_imgsys->sr_para.decision_param,  \
                                   _buffer);                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

#define IMG_TOP_CONTROL_LOG_SUBMODULE_V4(MOD_NAME, SUBMODULE_IDX, FMT, ARG...) \
  do {                                                                         \
    if (debug_flag & MTK_ISP_PERFRAME_LOG) {                                   \
      CAM_ULOGMD(                                                              \
          "[FrameNo:%d][SenorIdx:%d][UserId:%#lx][Stage:%d(%s)]"               \
          "[MOD:%s] Final(%d) " FMT,                                           \
          static_cast<uint32_t>(ctrl->base->u8Id), BaseClass::getSensorIdx(),  \
          BaseClass::getUserId(),                                              \
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage,  \
          Stage_str[ctrl->base_imgsys->rMapping_Info_with_sys_info             \
                        .mapping_info.eStage]                                  \
              .c_str(),                                                        \
          MOD_NAME, BaseClass::isEnable(ctrl, SUBMODULE_IDX), ##ARG);          \
    }                                                                          \
    if (ctrl->base_imgsys->sr_para.enable &&                                   \
        (debug_flag & MTK_ISP_PERFRAME_LOG)) {                                 \
      char _buffer[MTKISPHAL_LOG_LINE_CNT];                                    \
      size_t _contentLen =                                                     \
          ::snprintf(_buffer, sizeof(_buffer), "[%s] Final(%d) " FMT,          \
                     MOD_NAME, BaseClass::isEnable(ctrl, SUBMODULE_IDX),       \
                     ##ARG);                                                   \
      if (_contentLen > 0) {                                                   \
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance() \
            ->submitDecisionRecord(ctrl->base_imgsys->sr_para.pHalMeta,        \
                                   ctrl->base_imgsys->sr_para.decision_param,  \
                                   _buffer);                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

#define ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(_module, _literalTag, _warnMs, \
                                          _abortMs, _dispatchKey, _user) \
  if (!_user)                                                            \
  CAM_ULOG_TAGLIFE_CUSTGUARD(_module, _literalTag, _warnMs, _abortMs,    \
                             _dispatchKey)

#define ISPHAL_FCLOSE(...)                        \
  if (fclose(__VA_ARGS__) < 0) {                  \
    CAM_ULOGME("fclose return negative result."); \
  }

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_UTILS_LOG_H_
