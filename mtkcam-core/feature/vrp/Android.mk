# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.
#
# MediaTek Inc. (C) 2020. All rights reserved.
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

# -----------------------------------------------------------------------------
# private headers for VRP implementation
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)
LOCAL_MODULE := libfeature_vrp_headers_private
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc

# dependency of featurePipe
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/../core/featurePipe/core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/../core/featurePipe/core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/../core/featurePipe/p2g/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/../core/featurePipe/streaming

include $(MTKCAM_BUILD_HEADER_LIBRARY)


# -----------------------------------------------------------------------------
# VRP library
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)

# read global options
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
LOCAL_HEADER_LIBRARIES := $(MTKCAM_INCLUDE_HEADER_LIB)
LOCAL_CFLAGS := $(MTKCAM_CFLAGS)

ifeq ($(TARGET_BUILD_VARIANT),user)
LOCAL_CFLAGS += -DMTKCAM_TARGET_BUILD_VARIANT="'u'"
endif
ifeq ($(TARGET_BUILD_VARIANT),userdebug)
LOCAL_CFLAGS += -DMTKCAM_TARGET_BUILD_VARIANT="'d'"
endif
ifeq ($(TARGET_BUILD_VARIANT),eng)
LOCAL_CFLAGS += -DMTKCAM_TARGET_BUILD_VARIANT="'e'"
endif

# specific headers
LOCAL_HEADER_LIBRARIES += libfeature_vrp_headers_private
LOCAL_HEADER_LIBRARIES += libstereoprovider_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.tuning_utils_headers

# source code (common)
LOCAL_SRC_FILES := \
		defs/ErrorCode.cpp \
		utils/RecorderUtil.cpp \
		utils/VrpDrawUtil.cpp \
		utils/VrpLog.cpp \
		nodes/vrpP2ANode.cpp \
		VideoReprocPipe.cpp \
		VideoReprocPipeBase.cpp

# YUV MCNR v1
LOCAL_SRC_FILES += \
		features/yuvmcnr/v1/VideoReprocPipeYuvMcnr.cpp \
		features/yuvmcnr/v1/VideoReprocPipeYuvMcnrLowLatency.cpp \
		features/yuvmcnr/v1/VideoReprocPipeHwme.cpp \
		features/yuvmcnr/v1/VideoReprocPipePureHwme.cpp \
		features/yuvmcnr/v1/VideoReprocPipeYuvMcnr2Pass.cpp

# StreamSettingProvider
LOCAL_SRC_FILES += \
		StreamSettingProvider/StreamSettingProvider.cpp \
		StreamSettingProvider/MCNRProvider.cpp


# dependent libraries
LOCAL_SHARED_LIBRARIES := \
		liblog \
		libcutils \
		libmtkcam.debugwrapper \
		libmtkcam_imgbuf_v2 \
		libmtkcam_stdutils \
		libmtkcam_ulog \
		libmtkcam_metadata \
		libcameracustom \
		libmtkcam_tuning_utils \
		libmtkcam_taskmgr \
		libmtkcam_streamutils \
		libmtkcam_feature_utils


# depthMapPipe dependency (use GFHal interface)
LOCAL_SHARED_LIBRARIES += \
		libcamalgo.vsf \
		libcamalgo.fdft \
		libmtkcam_jsondata \
		libcam.halsensor \
		libcamalgo.n3d \
		libfeature.stereo.provider \
		libmtkcam_tuning_utils \
		libfeatureiodrv_mem \
		libmtkcam_calibration_provider \
		libmtkcam_jsondata \
		libmtkcam_simager \
		libcam.hal3a.v3.nvram.v4l2 \
		libfeature.vsdof.3a_info_provider \
		libmtkcam_hwutils \
		libcam.utils.sensorprovider \
		libfeature.vsdof.hal


# featurePipe dependency (dynamic libraries)
LOCAL_SHARED_LIBRARIES += \
		libmtkcam.featurepipe.p2g \
		libmtkcam_tuning_utils \
		libcam.feature_utils \
		libmtkcam.featurepipe.vsdof.wrapper \
		libfeature.hdr10 \
		libpq_sec \
		libcamalgo.hdr10p \
		libfeature.mcnr

# face
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft

# C2PS
LOCAL_SHARED_LIBRARIES += libmtkcam_c2psperfctrl

# p2 driver
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_SHARED_LIBRARIES += libimgsys_main
else
LOCAL_SHARED_LIBRARIES += libcam.iopipe
endif

# featurePipe dependency (static libraries)
LOCAL_STATIC_LIBRARIES := \
		libmtkcam.featurepipe.core


# build shared library
LOCAL_MULTILIB := first
LOCAL_MODULE := libfeature_vrp
LOCAL_MODULE_TAGS := optional
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_SHARED_LIBRARY)

include $(call all-makefiles-under,$(LOCAL_PATH))
