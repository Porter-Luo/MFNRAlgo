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

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895))

LOCAL_PATH := $(call my-dir)


################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
#--------------------------------------------

LOCAL_SRC_FILES += flash_mgr.cpp
LOCAL_SRC_FILES += flash_mgr_m.cpp
LOCAL_SRC_FILES += flash_utils.cpp
LOCAL_SRC_FILES += flash_pline.cpp
LOCAL_SRC_FILES += flash_cct_quick2.cpp
LOCAL_SRC_FILES += flash_cct.cpp
LOCAL_SRC_FILES += flash_duty.cpp
LOCAL_SRC_FILES += flash_refine.cpp
LOCAL_SRC_FILES += platform/flash_algo_adapter.cpp
LOCAL_SRC_FILES += platform/flash_custom_adapter.cpp
LOCAL_SRC_FILES += platform/flash_platform_adapter.cpp

PLATFORM_FOLDER=$(MTKCAM_TARGET_BOARD_PLATFORM)
MY_TARGET_PLATFORM=$(MTKCAM_TARGET_BOARD_PLATFORM)

LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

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
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += lib3a.stat

LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
ifeq ($(MTKCAM_OPT_CUSTOM_FLASHLIGHT),yes)
LOCAL_SHARED_LIBRARIES += libcameracustom.flashlight
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_SHARED_LIBRARIES += libcameracustom.flashlight
endif
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.flash.v4l2_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include

#-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.v3.flash.v4l2
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include

LOCAL_MODULE := libcam.hal3a.v3.flash.v4l2_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
endif
