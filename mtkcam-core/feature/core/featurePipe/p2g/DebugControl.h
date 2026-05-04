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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_DEBUGCONTROL_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_DEBUGCONTROL_H_

#define FORCE_AUTO 0
#define FORCE_ON 1
#define FORCE_OFF 2

#define KEY_FORCE_CHECK_PATH  "vendor.debug.p2g.force.check_path"
#define KEY_USE_FAT_POOL      "vendor.debug.p2g.force.fatpool"
#define KEY_USE_PP_POOL       "vendor.debug.p2g.force.pingpongpool"
#define KEY_INDEPEND_ISPHAL   "vendor.debug.p2g.force.independ.isphal"
#define KEY_UFO_IMG4O         "vendor.debug.p2g.force.ufo.img4o"
#define KEY_BUFFER_ROUND      "vendor.debug.p2g.force.buffer.round"
#define KEY_BATCH_TUNING      "vendor.debug.p2g.force.batch.tuning"
#define KEY_WPE_TUNING        "vendor.debug.p2g.force.wpe.tuning"
#define KEY_LWPE              "vendor.debug.p2g.force.lwpe"
#define KEY_HW_MVP            "vendor.debug.p2g.force.hwmvp"
#define KEY_HW_MM             "vendor.debug.p2g.force.hwmm"
#define KEY_HW_MEL1           "vendor.debug.p2g.force.hwmel1"
#define KEY_HW_MM_GYRO        "vendor.debug.p2g.force.hwmm.gyro"
#define KEY_ISP_VER           "vendor.debug.p2g.force.ispver"
#define KEY_FORCE_TH_RELEASE  "vendor.debug.p2g.force.thread.release"
#define KEY_FORCE_NRX         "vendor.debug.p2g.force.nrx"
#define KEY_FORCE_NRX_COST    "vendor.debug.p2g.force.nrx.cost"
#define KEY_FORCE_ISO_THRES   "vendor.debug.p2g.force.iso.threshold"
#define KEY_FORCE_ISO_OFFSET  "vendor.debug.p2g.force.iso.offset"
#define KEY_FORCE_POWER_MODE  "vendor.debug.p2g.force.power.mode"
#define KEY_FORCE_RING_BUFFER "vendor.debug.p2g.force.smvr.ringbuf"
#define KEY_FORCE_TNC_CURR    "vendor.debug.p2g.force.tnc.current"
#define KEY_FORCE_CSMCSO_N2   "vendor.debug.p2g.force.csmcso.n2"
#define KEY_FORCE_GYRO_LATEST "vendor.debug.p2g.force.gyro.latest"
#define KEY_FORCE_FW_COST     "vendor.debug.p2g.force.fw.cost"
#define KEY_FORCE_CLUSTER_SIZE "vendor.debug.p2g.force.clustersize"
#define KEY_FORCE_P2SKIP_MODE "vendor.debug.p2g.force.p2skipmode"
#define KEY_P2SKIP_NO_REPEAT  "vendor.debug.p2g.force.nonrepeating"
#define KEY_P2SKIP_CTRLCACHE  "vendor.debug.p2g.force.ctrlcache"
#define KEY_SECURE            "vendor.debug.p2g.force.secure"
#define KEY_SEQ_ENQ           "vendor.debug.p2g.force.seq.enq"
#define KEY_PRINT_TARGET      "vendor.debug.p2g.print.target"
#define KEY_USE_POOL_CB       "vendor.debug.p2g.force.poolcb"
#define KEY_PRINT_ENGINE      "vendor.debug.p2g.engine.printio"
#define KEY_PRINT_MGR         "vendor.debug.p2g.mgr.printio"
#define KEY_PRINT_IMGSTREAM   "vendor.debug.p2g.print.imgstream"
#define KEY_PRINT_ISPHAL      "vendor.debug.p2g.print.isphal"
#define KEY_PRINT_FWMVP       "vendor.debug.p2g.print.fwmvp"
#define KEY_PRINT_WMR         "vendor.debug.p2g.print.wmr"
#define KEY_PRINT_GYRO        "vendor.debug.p2g.print.gyro"
#define KEY_PRINT_FPMAPPINGINFO  "vendor.debug.p2g.print.fpmappinginfo"
#define KEY_PRINT_ISPMAPPINGINFO "vendor.debug.p2g.print.ispmappinginfo"
#define KEY_TRACE_P2SKIP      "vendor.debug.p2g.skip.log"
#define KEY_TRACE_GSYNC       "vendor.debug.p2g.trace.gsync"
#define KEY_TRACE_GSYNC_HUB   "vendor.debug.p2g.trace.gsync.hub"
#define KEY_TRACE_BUF_CACHE   "vendor.debug.p2g.trace.buffercache"
#define KEY_TRACE_RUN_INFO    "vendor.debug.p2g.trace.runinfo"
#define KEY_DIP_INTERLEAVE    "vendor.debug.p2g.dip.interleave"
#define KEY_ME_INK_MODE0      "vendor.debug.p2g.engine.me.ink.mode0"
#define KEY_IDI_REMOVAL       "vendor.debug.p2g.idi.removal"
#define KEY_PRINT_BPMAP       "vendor.debug.p2g.engine.print.bpmap"

#define KEY_FORCE_MM_BUF_SWITCH "vendor.debug.p2g.force.mm.buf.switch"
#define KEY_MM_BUF_SWITCH_ALLOW_LATEST_GYRO \
    "vendor.debug.p2g.mm.buf.switch.allow.latest.gyro"

#define VAL_FORCE_CHECK_PATH          0
#define VAL_USE_FAT_POOL              1
#define VAL_USE_PP_POOL               1
#define VAL_INDEPEND_ISPHAL           1
#define VAL_USE_POOL_CB               0
#define VAL_BUFFER_ROUND              3
#define VAL_BATCH_TUNING              1
#define VAL_WPE_TUNING                0
#define VAL_LWPE                      0
#define VAL_HW_MVP                    0
#define VAL_HW_MM                     0
#define VAL_HW_MEL1                   0
#define VAL_HW_MM_GYRO                1
#define VAL_XTR                       0
#define VAL_ISP_VER                   0
#define VAL_SECURE                    0
#define VAL_SEQ_ENQ                   0
#define VAL_XTR_TEST                  0
#define VAL_PRINT_ENGINE              0
#define VAL_PRINT_MGR                 0
#define VAL_PRINT_IMGSTREAM           0
#define VAL_PRINT_ISPHAL              0
#define VAL_PRINT_FWMVP               0
#define VAL_PRINT_WMR                 0
#define VAL_PRINT_GYRO                0
#define VAL_PRINT_FPMAPPINGINFO       0
#define VAL_PRINT_ISPMAPPINGINFO      0
#define VAL_DIP_INTERLEAVE            0
#define VAL_ME_INK_MODE0              0
#define VAL_PRINT_BPMAP               0
#define VAL_CLUSTER_SIZE              5
#define VAL_P2SKIP_CTRLCACHE          1
#define VAL_MAX_LOOP_FRAMES           2

#define VAL_MM_BUF_SWITCH_ALLOW_LATEST_GYRO 1
#define VAL_SEQ_ENQ_MAX_WIDTH         1280

#define SUPPORT_MULTI_LAYER           0
#define SUPPORT_P2G                   1
#define ENABLE_CHECK_PATH             0

#define IS_ISP7_POOL_READY            0
#define IS_ISP7_MS_PATH_READY         0

#define TRACE_BUFFER_POOL_CTRL        0
#define TRACE_BUFFER_CACHE            0
#define TRACE_P2G_DOMAIN_TRANSFORM    0
#define TRACE_P2G_GSYNC               0
#define TRACE_P2G_GIMG                0
#define TRACE_P2G_BPMAP               0
#define TRACE_P2G_MGR                 0
#define TRACE_P2G_PATH_ENGINE         0
#define TRACE_P2G_RUN_CTRL            0
#define TRACE_P2G_RUN_INFO            0
#define TRACE_P2SKIP                  0
#define TRACE_P2SW_UTIL               0
#define TRACE_P2HW_UTIL               0
#define TRACE_GYRO_UTIL               0
#define TRACE_FWMVP_UTIL              0
#define TRACE_DUMP_UTIL               0
#define TRACE_SENSOR_CONTEXT          0
#define TRACE_STAGE_UTIL              0
#define TRACE_P2G_HW_SELECTOR         0
#define TRACE_P2G_PORT_SELECTOR       0

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_DEBUGCONTROL_H_

#ifdef PIPE_MODULE_TAG
#undef PIPE_MODULE_TAG
#endif  // PIPE_MODULE_TAG

#define PIPE_MODULE_TAG "MtkCam/P2G"

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_DEBUGCONTROL_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_DEBUGCONTROL_H_
#endif  // FEATURE_CORE_FEATUREPIPE_P2G_DEBUGCONTROL_H_
