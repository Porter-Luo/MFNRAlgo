# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2010. All rights reserved.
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

#
#
LOCAL_PATH:= $(call my-dir)

################################################################################
# LOCAL_MODULE := libalgo.aosp.log
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

LOCAL_SRC_FILES += common/algo_aosp_log.cpp
LOCAL_SRC_FILES += common/algo_aosp_prop.cpp

LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libispinterpreter_mtkcam_headers

LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

LOCAL_MODULE := libalgo.aosp.log
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# LOCAL_MODULE := libispinterpreter_mtkcam_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isp_fw_interpreter/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isp_fw_interpreter/$(ISPHAL_MAJOR_VER)/tnc_interpreter
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isp_fw_interpreter/$(ISPHAL_MAJOR_VER)/fus_interpreter
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isp_fw_interpreter/$(ISPHAL_MAJOR_VER)/ltm_interpreter

# custom
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa

# util
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/lib/libutility/utilSystem \
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include

LOCAL_MODULE := libispinterpreter_mtkcam_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# LOCAL_MODULE := libispinterpreter_mtkcam
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

LOCAL_MODULE_TAGS := optional

LOCAL_PRELINK_MODULE:=false

LOCAL_ARM_MODE := arm
CFLAGS+= -fno-strict-aliasing -Os

LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT

ifeq ($(strip $(TARGET_BOARD_PLATFORM)),mt8195)
    LOCAL_CFLAGS += -DLTMS_BLK_NUM_TABLE_70
endif

$(info "ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER)")

#-----------------------------------------------------------
#  Source Code (Add SRC_FILES only if file exits)
#-----------------------------------------------------------
FW_INTERPRETER_PREFIX := $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isp_fw_interpreter
# tnc
PATH_TO_FILE := $(ISPHAL_MAJOR_VER)/tnc_interpreter/tnc_interpreter.cpp
ifneq ("$(wildcard $(FW_INTERPRETER_PREFIX)/$(PATH_TO_FILE))","")
    LOCAL_SRC_FILES += $(PATH_TO_FILE)
endif
# fus
PATH_TO_FILE := $(ISPHAL_MAJOR_VER)/fus_interpreter/fus_interpreter.cpp
ifneq ("$(wildcard $(FW_INTERPRETER_PREFIX)/$(PATH_TO_FILE))","")
    LOCAL_SRC_FILES += $(PATH_TO_FILE)
endif
# ltm
PATH_TO_FILE := $(ISPHAL_MAJOR_VER)/ltm_interpreter/ltm_interpreter.cpp
ifneq ("$(wildcard $(FW_INTERPRETER_PREFIX)/$(PATH_TO_FILE))","")
    LOCAL_SRC_FILES += $(PATH_TO_FILE)
endif

#-----------------------------------------------------------
#  CFLAGS
#-----------------------------------------------------------
# FPGA EP USE
ifeq ($(ISPHAL_EP_ENABLE),yes)
LOCAL_CFLAGS += -DISP_HAL_MT6983
endif

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)

#-----------------------------------------------------------
#  Libraries
#-----------------------------------------------------------
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils

LOCAL_SHARED_LIBRARIES := \
    libcutils \
    liblog
LOCAL_SHARED_LIBRARIES += libcamalgo.utility
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils libcam.hal3a.utils
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

#For Tone
LOCAL_SHARED_LIBRARIES += libaaa_tnc
LOCAL_SHARED_LIBRARIES += libaaa_ltm

#For FUS
LOCAL_SHARED_LIBRARIES += libcamalgo.fus


ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_CFLAGS += -DUSING_MTK_LDVT
    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
endif

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_HEADER_LIBRARIES += libispinterpreter_mtkcam_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers

LOCAL_MODULE:= libispinterpreter_mtkcam
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#LOCAL_MULTILIB := 32

include $(MTKCAM_SHARED_LIBRARY)
include $(call all-makefiles-under,$(LOCAL_PATH))
