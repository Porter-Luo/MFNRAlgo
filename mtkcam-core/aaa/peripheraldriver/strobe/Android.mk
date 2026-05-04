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

################################################################################
#
################################################################################

LOCAL_PATH := $(call my-dir)


################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
#--------------------------------------------

LOCAL_SRC_FILES += strobe_hal.cpp
LOCAL_SRC_FILES += strobe_drv.cpp
LOCAL_SRC_FILES += strobe_drv_flashlight.cpp
LOCAL_SRC_FILES += strobe_drv_flashlight_fops.cpp
LOCAL_SRC_FILES += strobe_drv_led.cpp
LOCAL_SRC_FILES += strobe_drv_v4l2.cpp
LOCAL_SRC_FILES += strobe_drv_v4l2_fops.cpp
LOCAL_SRC_FILES += strobe_utils.cpp

PLATFORM_FOLDER=$(MTKCAM_TARGET_BOARD_PLATFORM)
MY_TARGET_PLATFORM=$(MTKCAM_TARGET_BOARD_PLATFORM)

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
#
#-----------------------------------------------------------
#
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

ifeq ($(MTKCAM_OPT_CUSTOM_FLASHLIGHT),yes)
LOCAL_SHARED_LIBRARIES += libcameracustom.flashlight
endif

ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_SHARED_LIBRARIES += libcameracustom.flashlight
endif
#-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.v3.strobe
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#include $(call all-makefiles-under,$(LOCAL_PATH))

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa_hal_ctrl
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)

LOCAL_MODULE := libcam.hal3a.v3.strobe_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
