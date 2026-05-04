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

ifdef MTK_TARGET_PROJECT

LOCAL_PATH := $(call my-dir)
################################################################################
# LOCAL_MODULE := libmtkcam_core_headers
################################################################################
include $(CLEAR_VARS)
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers
LOCAL_HEADER_LIBRARIES += liblog_headers
LOCAL_HEADER_LIBRARIES += libsystem_headers
LOCAL_HEADER_LIBRARIES += device_kernel_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_graphics_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_impl_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += mtkcam_halif_headers

LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libutils_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libcutils_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += liblog_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libsystem_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += device_kernel_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_graphics_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_impl_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += mtkcam_interfaces_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += mtkcam_halif_headers

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)

LOCAL_MODULE := libmtkcam_core_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)

#Split build wrap
ifdef MTK_TARGET_PROJECT

-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/main/acdk/acdk.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
$(info "MTKCAM_TARGET_BOARD_PLATFORM=$(MTKCAM_TARGET_BOARD_PLATFORM)")

################################################################################
# Build camera modules in normal case
################################################################################
$(info MTK_CAM_TINYMW_SUPPORT=$(MTK_CAM_TINYMW_SUPPORT))
$(info "MTKCAM_IP_BASE=$(MTKCAM_IP_BASE)")
$(info "IS_SMT_PURE=$(IS_SMT_PURE)")



ifeq ($(MTK_CAM_TINYMW_SUPPORT),yes)
ifeq ($(MTKCAM_IP_BASE),1)
ifeq ($(CAMERA_HAL_VERSION),3)

# IS_SMT_PURE defined in: acdk/acdk.mk
ifeq ($(IS_SMT_PURE),1)
CAMERA_BUILD_FOLDER := $(SMT_PURE_BUILD_FOLDER)
$(info "build mtkcam for smt pure $(CAMERA_BUILD_FOLDER)")

else

CAMERA_BUILD_FOLDER := utils pipeline feature thirdparty aaa hw coredev ipc ca taskmgr
$(info "build as unified mtkcam (>ISP6)")
endif

########################### include $(call all-named-subdir-makefiles, $(CAMERA_BUILD_FOLDER))
include $(wildcard $(addsuffix /Android.mk, $(addprefix $(LOCAL_PATH)/,$(CAMERA_BUILD_FOLDER))))

endif #CAMERA_HAL_VERSION
endif #MTKCAM_IP_BASE
endif #MTK_CAM_TINYMW_SUPPORT
endif #MTK_TARGET_PROJECT

CAMERA_BUILD_FOLDER := utils/mc hw/aie

########################### include $(call all-named-subdir-makefiles, $(CAMERA_BUILD_FOLDER))
include $(wildcard $(addsuffix /Android.mk, $(addprefix $(LOCAL_PATH)/,$(CAMERA_BUILD_FOLDER))))

endif #MTK_TARGET_PROJECT
