## Copyright Statement:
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
##
LOCAL_PATH := $(call my-dir)

# -----------------------------------------------------------------------------
# Header Library
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/feature/aicapture/$(MTKCAM_OPT_ISP_VER)/

LOCAL_MODULE := libaicapturecore_headers
include $(MTKCAM_BUILD_HEADER_LIBRARY)

# -----------------------------------------------------------------------------
# Shared Library
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------
$(info YUTING $(MTKCAM_TARGET_BOARD_PLATFORM) $(MTKCAM_OPT_ISP_VER))
LOCAL_SRC_FILES += core.cpp
LOCAL_SRC_FILES += frameprocessor.cpp
LOCAL_SRC_FILES += framecomposer.cpp
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_pipeline
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
#fefm/warp
LOCAL_SHARED_LIBRARIES += libimgsys_main
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
#swme
LOCAL_SHARED_LIBRARIES += libcamalgo.Mfbllwrapper
#unpack/homo
LOCAL_SHARED_LIBRARIES += libcamalgo.aibcwrapper
LOCAL_SHARED_LIBRARIES += libcamalgo.aibc
LOCAL_SHARED_LIBRARIES += libcamalgo.drc
#nr
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
#algo
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_faceResultHandler
#mstm
ifneq ($(strip $(MTKCAM_HAVE_AISHUTTER2_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += libcamalgo.ais2.mstm
endif
#tuning
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lscMgrApi

#exif
LOCAL_SHARED_LIBRARIES += libmtkcam_exif
#face_relight
LOCAL_SHARED_LIBRARIES += libfacerelight
#ai_color
LOCAL_SHARED_LIBRARIES += libmtkcam_aicolor
#-----------------------------------------------------------
LOCAL_STATIC_LIBRARIES += libaicapture.isp
LOCAL_STATIC_LIBRARIES += libaicapture.fefm
LOCAL_STATIC_LIBRARIES += libaicapture.swme
LOCAL_STATIC_LIBRARIES += libaicapture.buf
LOCAL_STATIC_LIBRARIES += libaicapture.warp
LOCAL_STATIC_LIBRARIES += libaicapture.homo
LOCAL_STATIC_LIBRARIES += libaicapture.model
LOCAL_STATIC_LIBRARIES += libaicapture.postalgo
LOCAL_STATIC_LIBRARIES += libaicapture.blur
LOCAL_STATIC_LIBRARIES += libaicapture.tuning
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES := libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += liblog_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libaicapturecore_headers
LOCAL_HEADER_LIBRARIES += libaicapture.tuning_headers
LOCAL_HEADER_LIBRARIES += libcam.feature_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
#tuning
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers
LOCAL_HEADER_LIBRARIES += libcam_db_module_headers
#-----------------------------------------------------------
LOCAL_MODULE := libaicapturecore
LOCAL_MULTILIB := first
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
include $(MTKCAM_SHARED_LIBRARY)
