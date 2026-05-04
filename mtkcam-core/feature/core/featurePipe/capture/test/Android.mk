# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2015. All rights reserved.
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

################################################################################
#
################################################################################
LOCAL_PATH := $(call my-dir)
################################################################################
# Header Library
################################################################################
include $(CLEAR_VARS)

LOCAL_MODULE := libfeaturePipe_headers

LOCAL_EXPORT_C_INCLUDE_DIRS := $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core/featurePipe/capture
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/include

include $(MTKCAM_BUILD_HEADER_LIBRARY)
################################################################################
include $(CLEAR_VARS)
################################################################################
GCOV:=$(strip no)
################################################################################
#
LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT=1
################################################################################
LOCAL_SRC_FILES += main.cpp
LOCAL_SRC_FILES += CaptureFeaturePipeUT_Common.cpp
LOCAL_SRC_FILES += CaptureFeaturePipeUT_Environment.cpp
LOCAL_SRC_FILES += Suite_CaptureFeaturePipe.cpp

# platform codes
ifeq ($(MTKCAM_OPT_ISP_VER),65)
  LOCAL_CFLAGS += -DCAPTURE_PIPE_IPVER=65
else ifeq ($(MTKCAM_OPT_ISP_VER),70)
  LOCAL_CFLAGS += -DCAPTURE_PIPE_IPVER=70
else ifeq ($(MTKCAM_OPT_ISP_VER),76)
  LOCAL_CFLAGS += -DCAPTURE_PIPE_IPVER=70
else
  # default version
  LOCAL_CFLAGS += -DCAPTURE_PIPE_IPVER=0
endif

$(info "==============v4l2======!!!!!!!!!!!!!!CAPTURETEST!!!!!!!!!!!!!!!!!============================")
$(info "LOCAL_PATH $(LOCAL_PATH)")
$(info "HALISP MTKCAM_AAA_PLATFORM=$(MTKCAM_AAA_PLATFORM)")
$(info "HALISP MTKCAM_DRV_INCLUDE=$(MTKCAM_DRV_INCLUDE)")
$(info "MTK_PATH_CUSTOM_PLATFORM="$(MTK_PATH_CUSTOM_PLATFORM))
$(info "ISPHAL_EP_ENABLE"=$(ISPHAL_EP_ENABLE))
$(info "==============v4l2======isp_hal============================")

################################################################################
LOCAL_HEADER_LIBRARIES := libfeaturePipe_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_algorithm_headers
################################################################################
LOCAL_STATIC_LIBRARIES := libgtest
################################################################################
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
################################################################################
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam.logicalmodule
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
################################################################################
LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.capture
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty.core
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
################################################################################
ifeq ($(strip $(GCOV)),yes)
LOCAL_CFLAGS += --coverage
LOCAL_LDFLAGS += --coverage
endif
################################################################################
LOCAL_MODULE := mtkcam-ut-p2c
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := tests
LOCAL_MULTILIB := first
include $(MTKCAM_BUILD_NATIVE_TEST)
################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
