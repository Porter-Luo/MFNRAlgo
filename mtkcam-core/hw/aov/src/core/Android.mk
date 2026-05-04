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

################################################################################################################
#
################################################################################################################
LOCAL_PATH := $(call my-dir)

################################################################################################################
#
################################################################################################################
include $(CLEAR_VARS)

#---------------------------------------------------------------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/aov/aovstream.mk

#---------------------------------------------------------------------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += mtk_kernel_headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_aov_sys_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_aov_plat_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_aov_cust_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libcam_db_ext_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libcam_db_module_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libcam_halisp_imp_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libisphalplugin_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += lib_idxmgr_impl_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += mtkcam_interfaces_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_core_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_hal3a_headers

#---------------------------------------------------------------------------------------------------------------
LOCAL_MODULE := libmtkcam_aov_core_headers

#------------------------------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################################################
#
################################################################################################################
include $(CLEAR_VARS)

#---------------------------------------------------------------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/aov/aovstream.mk

#---------------------------------------------------------------------------------------------------------------
LOCAL_SRC_FILES += AOVStreamCore.cpp

#---------------------------------------------------------------------------------------------------------------
ifeq ($(TARGET_BUILD_VARIANT), user)
MTKCAM_LOGENABLE_DEFAULT := 0
else
MTKCAM_LOGENABLE_DEFAULT := 1
endif

#---------------------------------------------------------------------------------------------------------------
LOCAL_CFLAGS += -DMTKCAM_LOGENABLE_DEFAULT=$(MTKCAM_LOGENABLE_DEFAULT)
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

#---------------------------------------------------------------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_aov_core_headers

#---------------------------------------------------------------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_pipemgr
LOCAL_SHARED_LIBRARIES += libmtkcam_aov_sys
LOCAL_SHARED_LIBRARIES += libmtkcam_aov_plat
LOCAL_SHARED_LIBRARIES += libmtkcam_aov_cust

#---------------------------------------------------------------------------------------------------------------
LOCAL_MODULE := libmtkcam_aov_core
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#---------------------------------------------------------------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################################################
#
################################################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
