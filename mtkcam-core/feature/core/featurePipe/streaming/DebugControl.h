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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_DEBUGCONTROL_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_DEBUGCONTROL_H_

#define KEY_FORCE_P2G_NO_FAT "vendor.debug.fpipe.p2g.nofat"
#define KEY_FORCE_EIS "vendor.debug.fpipe.force.eis"
#define KEY_FORCE_EIS_30 "vendor.debug.fpipe.force.eis30"
#define KEY_FORCE_EIS_QUEUE "vendor.debug.fpipe.force.eisq"
#define KEY_FORCE_WARP_PASS "vendor.debug.fpipe.force.warp.pass"
#define KEY_FORCE_WARP_P "vendor.debug.fpipe.force.preview.warp"
#define KEY_FORCE_WARP_R "vendor.debug.fpipe.force.record.warp"
#define KEY_FORCE_VMDP_P "vendor.debug.fpipe.force.preview.vmdp"
#define KEY_FORCE_VMDP_R "vendor.debug.fpipe.force.record.vmdp"
#define KEY_FORCE_BYPASS_VMDP "vendor.debug.fpipe.force.bypass.vmdp"
#define KEY_FORCE_EARLY_WARP_ENQ "vendor.debug.fpipe.force.earlywarpenq"
#define KEY_FORCE_GPU_OUT "vendor.debug.fpipe.force.gpu.out"
#define KEY_FORCE_GPU_RGBA "vendor.debug.fpipe.force.gpu.rgba"
#define KEY_FORCE_IMG3O "vendor.debug.fpipe.force.img3o"
#define KEY_FORCE_IMG3O_FMT "vendor.debug.fpipe.force.img3o.fmt"
#define KEY_FORCE_UFO "vendor.debug.fpipe.force.ufo"
#define KEY_FORCE_UFO_IMG3O "vendor.debug.fpipe.force.ufo.img3o"
#define KEY_FORCE_BUF "vendor.debug.fpipe.force.buf"
#define KEY_FORCE_DUMMY "vendor.debug.fpipe.force.dummy"
#define KEY_FORCE_TPI_YUV "vendor.debug.fpipe.force.tpi.yuv"
#define KEY_FORCE_TPI_YUV_R "vendor.debug.fpipe.force.tpi.yuv_r"
#define KEY_FORCE_TPI_ASYNC "vendor.debug.fpipe.force.tpi.async"
#define KEY_FORCE_TPI_APP_DISP "vendor.debug.fpipe.force.tpi.app.disp"
#define KEY_FORCE_TPI_APP_REC "vendor.debug.fpipe.force.tpi.app.rec"
#define KEY_ENABLE_DUMMY "vendor.debug.fpipe.enable.dummy"
#define KEY_USE_PER_FRAME_SETTING "vendor.debug.fpipe.frame.setting"
#define KEY_DEBUG_DUMP "vendor.debug.fpipe.force.dump"
#define KEY_DEBUG_DUMP_COUNT "vendor.debug.fpipe.force.dump.count"
#define KEY_DEBUG_DUMP_BY_RECORDNO "vendor.debug.fpipe.dump.by.recordno"
#define KEY_DEBUG_DUMP_SCOPE "vendor.debug.fpipe.dump.scope"
#define KEY_DEBUG_DUMP_GROUP "vendor.debug.fpipe.dump.group"
#define KEY_DEBUG_TOPOLOGY "vendor.debug.fpipe.print.topology"
#define KEY_DEBUG_IOCTRL "vendor.debug.fpipe.print.ioctrl"
#define KEY_DEBUG_MEDIATOR "vendor.debug.fpipe.print.sync.mediator"
#define KEY_FORCE_PRINT_IO "vendor.debug.fpipe.force.printio"
#define KEY_FORCE_PRINT_P2G "vendor.debug.fpipe.force.printp2g"
#define KEY_FORCE_PRINT_P2SWUTIL "vendor.debug.fpipe.force.printp2swutil"
#define KEY_FORCE_PRINT_TIMER "vendor.debug.fpipe.force.print.timer"
#define KEY_FORCE_ERASE_TUNBUF "vendor.debug.fpipe.force.erase.tunbuf"
#define KEY_ENABLE_SLAVENR "vendor.debug.fpipe.enable.slavenr"
#define KEY_ENABLE_PHYSICAL_NR "vendor.debug.fpipe.enable.physicalnr"
#define KEY_ENABLE_SYNC_CTRL "vendor.debug.fpipe.enable.sync.ctrl"
#define KEY_DEBUG_ENCODE_PREVIEW "vendor.debug.eis.encodepreview"
#define KEY_FORCE_GROUP_SYNC "vendor.debug.fpipe.force.group.sync"
#define KEY_FORCE_HW_GROUP_SYNC "vendor.debug.fpipe.force.hw.group.sync"
#define KEY_FORCE_CLEAR_F0 "vendor.debug.fpipe.force.clear.f0"
#define KEY_FORCE_CLEAR_F1 "vendor.debug.fpipe.force.clear.f1"
#define KEY_FORCE_CLEAR_ME "vendor.debug.fpipe.force.clear.me"
#define KEY_FORCE_COST "vendor.debug.fpipe.force.cost"
#define KEY_FORCE_COST_LEVEL "vendor.debug.fpipe.force.cost.level"
#define KEY_FORCE_COST_THRESHOLD "vendor.debug.fpipe.force.cost.threshold"
#define KEY_FORCE_COST_INTERVAL0 "vendor.debug.fpipe.force.cost.interval0"
#define KEY_FORCE_COST_INTERVAL1 "vendor.debug.fpipe.force.cost.interval1"
#define KEY_FORCE_COST_INTERVAL2 "vendor.debug.fpipe.force.cost.interval2"
#define KEY_DEBUG_DRAW_COST_WPE "vendor.debug.fpipe.draw.cost.wpe"

#define KEY_DEBUG_MDP_WRAPPER "vendor.debug.mdpw"
#define KEY_DEBUG_MDP_WRAPPER_DISABLE_PQ "vendor.debug.mdpw.disable.pq"

#define KEY_FORCE_MCNR_DSMODE   "vendor.debug.fpipe.mcnr.dsmode"
#define KEY_FORCE_MCNR_LAYER    "vendor.debug.fpipe.mcnr.layer"
#define KEY_FORCE_MCNR_INKMODE  "vendor.debug.fpipe.mcnr.inkmode"
#define KEY_FORCE_MCNR_AI_INKMODE  "vendor.debug.fpipe.mcnr.ai.inkmode"
#define KEY_FORCE_MCNR_ZOOM     "vendor.debug.fpipe.mcnr.zoom"
#define KEY_FORCE_MCNR_ME_ONE_PASS "vendor.debug.fpipe.mcnr.me.onepass"
#define KEY_FORCE_MCNR_PROBE_DL   "vendor.debug.fpipe.mcnr.probe_dl"
#define KEY_FORCE_MCNR_8K_LMV    "vendor.debug.fpipe.mcnr.8k_lmv"

#define KEY_DEBUG_TPI "vendor.debug.tpi.s"
#define KEY_DEBUG_TPI_LOG "vendor.debug.tpi.s.log"
#define KEY_DEBUG_TPI_DUMP "vendor.debug.tpi.s.dump"
#define KEY_DEBUG_TPI_ERASE "vendor.debug.tpi.s.erase"
#define KEY_DEBUG_TPI_SCAN "vendor.debug.tpi.s.scan"
#define KEY_DEBUG_TPI_BYPASS "vendor.debug.tpi.s.bypass"
#define KEY_DEBUG_TPI_FOVA "vendor.debug.fpipe.force.tpi.zoom"

#define KEY_DEBUG_WARP_ENDTIME_DEC "vendor.debug.warp.endtime.decrease"

#define STR_ALLOCATE "pool allocate:"

#define MAX_TPI_COUNT (3)
#define MAX_PRE_TPI_COUNT (3)
#define MAX_WARP_NODE_COUNT ((MUINT32)2)
#define MAX_VMDP_NODE_COUNT ((MUINT32)2)
#define MAX_APP_NODE_COUNT ((MUINT32)2)
#define MAX_P2G_COUNT ((MUINT32)2)
#define MAX_HW_PORT_COUNT ((MUINT32)2)

#define BUF_ALLOC_ALIGNMENT_BIT ((MUINT32)6)  // 64 align

#define TPI_RECORD_QUEUE_DELAY_CNT ((MUINT32)0)

#define USE_YUY2_FULL_IMG 1
#define USE_NV21_FULL_IMG 1
#define USE_WPE_STAND_ALONE 0

#define SUPPORT_3A_HAL 1
#define SUPPORT_ISP_HAL 1
#define SUPPORT_GRAPHIC_BUFFER 1
#define SUPPORT_GPU_YV12 1
#define SUPPORT_GPU_CROP 1
#define SUPPORT_VENDOR_NODE 0
#define SUPPORT_DUMMY_NODE 0
#define SUPPORT_FAKE_EIS_30 0
#define SUPPORT_FAKE_WPE 0
#define SUPPORT_WPE 0

#define SUPPORT_P2AMDP_THREAD_MERGE 0

#define SUPPORT_VENDOR_SIZE 0
#define SUPPORT_VENDOR_FORMAT 0
#define SUPPORT_VENDOR_FULL_FORMAT eImgFmt_NV21

#define DEBUG_TIMER 1

#define DEV_VFB_READY 0
#define DEV_P2B_READY 0

#define NO_FORCE 0
#define FORCE_ON 1
#define FORCE_OFF 2

#define VAL_FORCE_P2G_NO_FAT 0
#define VAL_FORCE_EIS 0
#define VAL_FORCE_EIS_30 0
#define VAL_FORCE_EIS_QUEUE 0
#define VAL_FORCE_WARP_PASS 0
#define VAL_FORCE_GPU_OUT 0
#define VAL_FORCE_GPU_RGBA (!SUPPORT_GPU_YV12)
#define VAL_FORCE_IMG3O 0
#define VAL_FORCE_BUF 0
#define VAL_FORCE_DUMMY 0
#define VAL_FORCE_TPI_YUV 0
#define VAL_FORCE_TPI_YUV_R 0
#define VAL_FORCE_TPI_ASYNC 0
#define VAL_FORCE_TPI_APP_DISP 0
#define VAL_FORCE_TPI_APP_REC 0
#define VAL_DEBUG_TPI_LOG 0
#define VAL_DEBUG_DUMP 0
#define VAL_DEBUG_DUMP_COUNT 1
#define VAL_DEBUG_DUMP_BY_RECORDNO 0
#define VAL_DEBUG_DUMP_SCOPE_BASIC 0
#define VAL_DEBUG_DUMP_SCOPE_DETAIL 1
#define VAL_DEBUG_DUMP_SCOPE_ALL 2
#define VAL_DEBUG_DUMP_GROUP_ALL 0xff
#define VAL_DEBUG_TOPOLOGY 0
#define VAL_DEBUG_IOCTRL 0
#define VAL_DEBUG_SYNCCTRL_MEDIATOR 1
#define VAL_SYNCCTRL_MEDIATOR_TIMEOUT 100
#define VAL_USE_PER_FRAME_SETTING 0
#define VAL_FORCE_PRINT_IO 0
#define VAL_FORCE_PRINT_TIMER 0
#define VAL_ENABLE_SLAVE_NR 1
#define VAL_ENABLE_PHYSICAL_NR 1
#define VAL_FORCE_WARP_P 1
#define VAL_FORCE_WARP_R 1
#define VAL_FORCE_VMDP_P 1
#define VAL_FORCE_VMDP_R 1
#define VAL_FORCE_BYPASS_VMDP 0
#define VAL_FORCE_EARLY_WARP_ENQ -1
#define VAL_DEBUG_ENDTIME_DEC 0
#define VAL_ENABLE_SYNC_CTRL 1
#define VAL_DEBUG_ENCODE_PREVIEW 0
#define VAL_MCNR_INKMODE -1
#define VAL_MCNR_AI_INKMODE 0
#define VAL_MCNR_ZOOM 1
#define VAL_FORCE_GROUP_SYNC 1
#define VAL_FORCE_HW_GROUP_SYNC 1
#define VAL_MCNR_PROBE_DL 0
#define VAL_FORCE_CLEAR_F0 0
#define VAL_FORCE_CLEAR_F1 0
#define VAL_FORCE_CLEAR_ME 0
#define VAL_FORCE_COST_DEFAULT -1
#define VAL_FORCE_COST_ON 1
#define VAL_FORCE_COST_OFF 0
#define VAL_FORCE_COST_LEVEL -1
#define VAL_FORCE_COST_THRESHOLD -1
#define VAL_FORCE_COST_INTERVAL0 -1
#define VAL_FORCE_COST_INTERVAL1 -1
#define VAL_FORCE_COST_INTERVAL2 -1
#define VAL_DEBUG_DRAW_COST_WPE 0

#define TRACE_STREAMING_FEATURE_COMMON 0
#define TRACE_STREAMING_FEATURE_DATA 0
#define TRACE_STREAMING_FEATURE_NODE 0
#define TRACE_STREAMING_FEATURE_PIPE 0
#define TRACE_STREAMING_FEATURE_USAGE 0
#define TRACE_STREAMING_FEATURE_TIMER 0
#define TRACE_STREAMING_FEATURE_TYPE 0
#define TRACE_ADV_PQ_CTRL 0
#define TRACE_SYNC_CTRL 0
#define TRACE_SYNC_CTRL_MEDIATOR 0
#define TRACE_IMG_BUFFER_STORE 0
#define TRACE_ROOT_NODE 0
#define TRACE_TOF_NODE 0
#define TRACE_P2A_NODE 0
#define TRACE_G_ME_NODE 0
#define TRACE_G_DS_NODE 0
#define TRACE_G_DIP_NODE 0
#define TRACE_P2SM_NODE 0
#define TRACE_G_P2SM_NODE 0
#define TRACE_NEXTIO 0
#define TRACE_EIS_NODE 0
#define TRACE_GPU_NODE 0
#define TRACE_VENDOR_NODE 0
#define TRACE_PMDP_NODE 0
#define TRACE_P2GROUP 0
#define TRACE_VMDP_NODE 0
#define TRACE_DUMMY_NODE 0
#define TRACE_NULL_NODE 0
#define TRACE_WARP_NODE 0
#define TRACE_HELPER_NODE 0
#define TRACE_QPARAMS_BASE 0
#define TRACE_WARP_BASE 0
#define TRACE_GPU_WARP 0
#define TRACE_WPE_WARP 0
#define TRACE_COOKIE_STORE 0
#define TRACE_NORMAL_STREAM_BASE 0
#define TRACE_P2DIP_STREAM_BASE 0
#define TRACE_IMG_STREAM_BASE 0
#define TRACE_WARP_STREAM_BASE 0
#define TRACE_GPU_WARP_STREAM_BASE 0
#define TRACE_WPE_WARP_STREAM_BASE 0
#define TRACE_MDP_WRAPPER 0
#define TRACE_SMVR_HAL 0
// dual zoom
#define TRACE_FOV_NODE 0
#define TRACE_FOVWARP_NODE 0
#define TRACE_FOV_HAL 0
#define TRACE_P2A_FOV 0
// dual preview mode
#define TRACE_N3D_NODE 0
#define TRACE_N3DP2_NODE 0
#define TRACE_EIS_Q_CONTROL 0
#define TRACE_TPI_MGR  0
#define TRACE_TPI_NODE 0
#define TRACE_TPI_ASYNC_NODE 0
#define TRACE_TPI_USAGE 0
#define TRACE_SFP_DEPTH_NODE 0
#define TRACE_SFP_BOKEH_NODE 0
#define TRACE_SFP_TOPOLOGY 0
#define TRACE_P2G_PATH_ENGINE 0
#define TRACE_P2G_P2SWUTIL 0
#define TRACE_P2G_P2HWUTIL 0
#define TRACE_P2G_MGR 0

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // _MTK_CAMERA_STREAMING_FEATURE_PIPE_DEBUG_CONTROL_H_

#ifdef PIPE_MODULE_TAG
#undef PIPE_MODULE_TAG
#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_DEBUGCONTROL_H_
#define PIPE_MODULE_TAG "MtkCam/StreamingPipe"
