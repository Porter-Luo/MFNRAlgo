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
# LOCAL_MODULE := libhal3a_utils_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include

LOCAL_MODULE := libhal3a_utils_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# LOCAL_MODULE := libcam.hal3a.utils
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Lib3A/hal3a.mk

# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += ISP3ADataPool.cpp
LOCAL_SRC_FILES += property_utils.cpp
LOCAL_SRC_FILES += string_utils.cpp

# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libhal3a_utils_headers libcam_ae_v4l2_headers libcam_awb_v4l2_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers libmtkcam_aaa_tils_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
else
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
endif

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
LOCAL_CFLAGS += -Wno-macro-redefined

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += lib3a.awb.core
LOCAL_SHARED_LIBRARIES += libcutils libutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_STATIC_LIBRARIES += lib3a.ccu.headers
LOCAL_SHARED_LIBRARIES += lib3a.af.core
LOCAL_SHARED_LIBRARIES += lib3a.af
LOCAL_SHARED_LIBRARIES += lib3a.ae
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.utils
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true

# #-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))

