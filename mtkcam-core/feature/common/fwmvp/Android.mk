# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2021. All rights reserved.
#
# BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
# THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
# RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
# AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
# EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
# MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
# NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
# SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
# SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
# THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
# THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
# CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
# SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
# STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
# CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
# AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
# OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
# MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
#
# The following software/firmware and/or related documentation ("MediaTek Software")
# have been modified by MediaTek Inc. All revisions are subject to any receiver's
# applicable license agreements with MediaTek Inc.

LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)
# -----------------------------------------------------------------------------
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
# -----------------------------------------------------------------------------
MCNR_ALGO_READY := yes
ifeq ($(MCNR_ALGO_READY),yes)
LOCAL_CFLAGS += -DMCNR_ALGO_READY=1
else
LOCAL_CFLAGS += -DMCNR_ALGO_READY=0
endif
# -----------------------------------------------------------------------------
LOCAL_SRC_FILES += FWMVPAdapterImpBase.cpp
LOCAL_SRC_FILES += FWMVPAdapterImpNormal.cpp
LOCAL_SRC_FILES += FWMVPAdapterImpIPC.cpp
LOCAL_SRC_FILES += FWMVP_Common.cpp
LOCAL_SRC_FILES += ipc/FWMVPIPCClient.cpp
# -----------------------------------------------------------------------------
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core/featurePipe/core/include
# -----------------------------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcamalgo.mcnr
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_mtk_client
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_common_client
# -----------------------------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcamalgo.mcnr_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
# -----------------------------------------------------------------------------
LOCAL_MODULE := libfeature.fwmvp
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_SHARED_LIBRARY)


###############################################################################
# libfeature.fwmvp.server
###############################################################################
include $(CLEAR_VARS)
# -----------------------------------------------------------------------------
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
# -----------------------------------------------------------------------------
MCNR_ALGO_READY := yes
ifeq ($(MCNR_ALGO_READY),yes)
LOCAL_CFLAGS += -DMCNR_ALGO_READY=1
else
LOCAL_CFLAGS += -DMCNR_ALGO_READY=0
endif
# -----------------------------------------------------------------------------
LOCAL_SRC_FILES += FWMVP_Common.cpp
LOCAL_SRC_FILES += ipc/FWMVPIPCServer.cpp
# -----------------------------------------------------------------------------
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core/featurePipe/core/include
# -----------------------------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcamalgo.mcnr
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_mtk_server
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_common_server
# -----------------------------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcamalgo.mcnr_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
# -----------------------------------------------------------------------------
LOCAL_MODULE := libcam_ipc_fwmvp_server
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_SHARED_LIBRARY)
