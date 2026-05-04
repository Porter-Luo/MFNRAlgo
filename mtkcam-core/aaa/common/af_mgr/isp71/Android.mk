# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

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

################################################################################
#
################################################################################

LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/driver.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/aaa/aaa.mk

MTKCAM_3A_PATH        := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/
RELATIVE_PATH_MTKCAM_3A_COMMON  := ../




$(info "========================AF_HAL============================")
$(info "TOP=$(TOP)")
$(info "MTKCAM_INCLUDE=$(MTKCAM_INCLUDE)")
$(info "MTKCAM_3A_PATH_IN_AF=$(MTKCAM_3A_PATH)")
$(info "MTK_PATH_SOURCE=$(MTK_PATH_SOURCE)")
$(info "MTK_PATH_COMMON=$(MTK_PATH_COMMON)")
$(info "MTK_PATH_CUSTOM=$(MTK_PATH_CUSTOM)")
$(info "MTKCAM_ALGO_INCLUDE=$(MTKCAM_ALGO_INCLUDE)")
$(info "MTKCAM_PATH_CUSTOM_PLATFORM=$(MTKCAM_PATH_CUSTOM_PLATFORM)")
$(info "MTKCAM_TARGET_BOARD_PLATFORM=$(MTKCAM_TARGET_BOARD_PLATFORM)")
$(info "MTKCAM_INCLUDE=$(MTKCAM_DRV_INCLUDE)")
$(info "========================AF_HAL============================")

# src
LOCAL_SRC_FILES += af_mgr_if.cpp
LOCAL_SRC_FILES += af_mgr.cpp
LOCAL_SRC_FILES += af_mgr_private.cpp
LOCAL_SRC_FILES += af_sync_mgr.cpp
LOCAL_SRC_FILES += af_cxu/af_cxu_if.cpp
LOCAL_SRC_FILES += af_cxu/af_cpu_imp.cpp

# header
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/include


# shared library
LOCAL_SHARED_LIBRARIES += lib3a.af.core
LOCAL_SHARED_LIBRARIES += lib3a.af
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libcam.hal3a.afassitmgr


LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL

LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include

# cflags
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_IT
endif
LOCAL_CFLAGS += -DMTKCAM_CCU_AF_SUPPORT
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6771)
LOCAL_CFLAGS += -DCCU_AF_FEATURE_EN=1
else
LOCAL_CFLAGS += -DCCU_AF_FEATURE_EN=0
endif
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#ifeq ($(HAVE_AEE_FEATURE),yes)
#    LOCAL_CFLAGS += -DHAVE_AEE_FEATURE
#endif

# header library
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam.afmgr_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

#-----------------------------------------------------------
#LOCAL_MODULE_TAGS := eng
LOCAL_MODULE := libcam.afmgr
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

include $(MTKCAM_SHARED_LIBRARY)
#include $(MTKCAM_STATIC_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#include $(call all-makefiles-under,$(LOCAL_PATH))

#--------------------include define-------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include

#------------------ip base new include path-----------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/cam

LOCAL_MODULE := libcam.afmgr_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)

################################################################################
#
################################################################################
#include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))

