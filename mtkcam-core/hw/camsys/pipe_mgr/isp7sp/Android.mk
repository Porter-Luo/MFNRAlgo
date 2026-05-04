# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2022. All rights reserved.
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

ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)
ifneq ($(BUILD_MTK_LDVT), yes)
ifneq (, $(findstring $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), $(ISP7SP_PLATFORM)))

LOCAL_PATH := $(call my-dir)

########## internal header library ##########
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam_pipemgr_$(strip $(ISP_GEN))_internal_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := both
LOCAL_HEADER_LIBRARIES := libmtkcam_core_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS := libmtkcam_core_headers
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/include

include $(MTKCAM_BUILD_HEADER_LIBRARY)

############### shared library ##############
include $(CLEAR_VARS)

LOCAL_MODULE_TAGS := optional

LOCAL_SRC_FILES := \
	PipeMgr.cpp \
	PipelineDeployment.cpp \
	CamsysDeployment.cpp \
	RequestLicense.cpp \
	RequestLicenseMgr.cpp \
	SensorPipe.cpp \
	SensorExternalIspPipe.cpp \
	RawPipe.cpp \
	PipeStream.cpp \
	StringProvider.cpp \
	DequeHelper.cpp \
	ISPVersionAdaptor.cpp \
	Utility.cpp

LOCAL_WHOLE_STATIC_LIBRARIES := \
	libmtkcam_pipemgr_utils

LOCAL_SHARED_LIBRARIES := \
	libutils \
	libcutils \
	liblog \
	libmtkcam_ulog \
	libmtkcam_sysutils \
	libmtkcam.debugwrapper \
	libMtkMediaController \
	libmtkcam_externalisploader \
	libapudcutils \
	libmtkcam_imgbuf_v2 \
	libmtkcam_perfctrl \

LOCAL_HEADER_LIBRARIES := \
	libmtkcam_headers \
	libmtkcam_core_headers \
	libmtkcam_android_headers \
	mtkcam_interfaces_headers \
	libmtkcam_pipemgr_$(strip $(ISP_GEN))_internal_headers \
	libmtkcam_pipemgr_mc_$(strip $(ISP_GEN))_internal_headers \
	mtk_kernel_headers.common \
	mtk_kernel_headers.$(MTKCAM_TARGET_BOARD_PLATFORM) \
	libapu_dcheader.$(MTKCAM_TARGET_BOARD_PLATFORM)

ifeq ($(strip $(ENABLE_PDE)), yes)
	LOCAL_CFLAGS += -DENABLE_PDE=true
else
	LOCAL_CFLAGS += -DENABLE_PDE=false
endif

ifeq ($(strip $(ENABLE_CAC)), yes)
	LOCAL_CFLAGS += -DENABLE_CAC=true
else
	LOCAL_CFLAGS += -DENABLE_CAC=false
endif

ifeq ($(strip $(ENABLE_CAC)), yes)
	LOCAL_CFLAGS += -DENABLE_RGBW=true
else
	LOCAL_CFLAGS += -DENABLE_RGBW=false
endif

ifeq ($(strip $(ENABLE_TIMEBOMB)), yes)
    LOCAL_CFLAGS += -DENABLE_TIMEBOMB=true
else
    LOCAL_CFLAGS += -DENABLE_TIMEBOMB=false
endif

ifeq ($(strip $(HAVE_AEE_FEATURE)), yes)
	LOCAL_CFLAGS += -DHAVE_AEE_FEATURE=true
else
	LOCAL_CFLAGS += -DHAVE_AEE_FEATURE=false
endif

LOCAL_MODULE := libmtkcam_pipemgr
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := both

include $(MTKCAM_SHARED_LIBRARY)

include $(call all-makefiles-under, $(LOCAL_PATH))

endif
endif
endif
