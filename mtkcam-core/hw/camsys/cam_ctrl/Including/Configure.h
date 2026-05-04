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

#ifndef HW_CAMSYS_CAM_CTRL_INCLUDING_CONFIGURE_H_
#define HW_CAMSYS_CAM_CTRL_INCLUDING_CONFIGURE_H_

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Complier-Time Configuration build option
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define CC_CFG_ENABLE_INTERNAL_READOUT_THREAD (0)
#define CC_CFG_ENABLE_PIPEDRV_SENSOR_CTRL (1)
#define CC_CFG_ENABLE_TIMER_FOR_REQ_WHILE_QUEUING (0)
#define CC_CFG_DISABLE_ENQ_CAMSV0 (0)
#define CC_CFG_DISABLE_ENQ_AIAWB (0)

#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
#define CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_QUEUING (1)
#define CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_EXPORTING (1)
#else
#define CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_QUEUING (0)
#define CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_EXPORTING (0)
#endif

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Running-Time Command control-string and default-value
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define CC_CMD_STR_SET_LOG_LEVEL "vendor.debug.camera.camctrl.log_level"
#define CC_CMD_VAL_SET_LOG_LEVEL (1)
//
#define CC_CMD_STR_DISABLE_SUSPEND_RELEASE_BUFFER\
  "vendor.debug.camera.camctrl.disable_suspend_release_buffer"
#define CC_CMD_VAR_DISABLE_SUSPEND_RELEASE_BUFFER (0)
//
#define CC_CMD_STR_ENABLE_CAM_BUF_USED_STATE\
  "vendor.debug.camera.camctrl.enable_cam_buf_used_state"
#define CC_CMD_VAR_ENABLE_CAM_BUF_USED_STATE (0)
//
#define CC_CMD_STR_ENABLE_RELEASE_BUFFER_WITH_DEBOUNCE\
  "vendor.debug.camera.camctrl.enable_release_buffer_with_debounce"
#define CC_CMD_VAR_ENABLE_RELEASE_BUFFER_WITH_DEBOUNCE (1)
//
#define CC_CMD_STR_RELEASE_BUFFER_MAX_DEBOUNCE_CNT\
  "vendor.debug.camera.camctrl.release_buffer_max_debounce_cnt"
#define CC_CMD_VAR_RELEASE_BUFFER_MAX_DEBOUNCE_CNT (10)
//
#define CC_CMD_STR_ENABLE_INTERNAL_READOUT_THREAD \
  "vendor.debug.camera.camctrl.enable_internal_readout_thread"
#define CC_CMD_VAL_ENABLE_INTERNAL_READOUT_THREAD (-1)
//
#define CC_CMD_STR_DISABLE_ASSIST_LAUNCHER_THREAD \
  "vendor.debug.camera.camctrl.disable_assist_launcher_thread"
#define CC_CMD_VAL_DISABLE_ASSIST_LAUNCHER_THREAD (0)
//
#define CC_CMD_STR_DISABLE_BUFFER_CREATION_THREAD \
  "vendor.debug.camera.camctrl.disable_buffer_creation_thread"
#define CC_CMD_VAL_DISABLE_BUFFER_CREATION_THREAD (1)
//
#define CC_CMD_STR_DISABLE_HANDLE_GATE_TRACE \
  "vendor.debug.camera.camctrl.disable_handle_gate_trace"
#define CC_CMD_VAL_DISABLE_HANDLE_GATE_TRACE (0)
//
#define CC_CMD_STR_ENABLE_HANDLE_GATE_ALL_TB \
  "vendor.debug.camera.camctrl.enable_handle_gate_all_tb"
#define CC_CMD_VAL_ENABLE_HANDLE_GATE_ALL_TB (0)
//
#define CC_CMD_STR_ENABLE_INITIAL_PAD \
  "vendor.debug.camera.camctrl.enable_initial_pad"
#define CC_CMD_VAL_ENABLE_INITIAL_PAD (3)
//
#define CC_CMD_STR_ENABLE_RESUME_PAD \
  "vendor.debug.camera.camctrl.enable_resume_pad"
#define CC_CMD_VAL_ENABLE_RESUME_PAD (1)
//
#define CC_CMD_STR_DISABLE_INFLIGHT_PAD \
  "vendor.debug.camera.camctrl.disable_inflight_pad"
#define CC_CMD_VAL_DISABLE_INFLIGHT_PAD (1)
//
#define CC_CMD_STR_CAM_BUF_DEF_DEPTH \
  "vendor.debug.camera.camctrl.cam_buf_def_depth"
#define CC_CMD_VAR_CAM_BUF_DEF_DEPTH (0)
//
#define CC_CMD_STR_RESERVED_BUFFER_CREATION_THREAD_NUM \
  "vendor.debug.camera.camctrl.reserved_buffer_creation_thread_num"
#define CC_CMD_VAR_RESERVED_BUFFER_CREATION_THREAD_NUM (5)
//
#define CC_CMD_STR_ENABLE_LOG_META "vendor.debug.camera.camctrl.log_meta"
#define CC_CMD_VAR_ENABLE_LOG_META (0xFFFFFFFF)
//
#define CC_CMD_STR_AVAILABLE_STREAMS "vendor.debug.camera.p1.available_streams"
#define CC_CMD_VAR_AVAILABLE_STREAMS (0)
//
#define CC_CMD_STR_SET_CC_MODE "vendor.debug.camera.camctrl.cc_mode"
#define CC_CMD_STR_SET_CC_TYPE "vendor.debug.camera.camctrl.cc_type"
//
#define CC_CMD_STR_DISABLE_EVENT_LOOP_THREAD \
  "vendor.debug.camera.camctrl.disable_event_loop_thread"
#define CC_CMD_VAL_DISABLE_EVENT_LOOP_THREAD (1)
//
#define CC_CMD_STR_ENABLE_INTERNAL_BUF_DUMP \
  "vendor.debug.camera.camctrl.enable_internal_buf_dump"
#define CC_CMD_VAL_ENABLE_INTERNAL_BUF_DUMP (0)
//
#define CC_CMD_STR_ENABLE_START_SENSOR \
  "vendor.debug.camera.camctrl.enable_start_sensor"
#define CC_CMD_VAL_ENABLE_START_SENSOR (0)
//
};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_INCLUDING_CONFIGURE_H_
