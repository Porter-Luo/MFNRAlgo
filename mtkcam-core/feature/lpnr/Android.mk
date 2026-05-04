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
#
LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
# Default version
LPNR_MODULE_VERSION               := default

ifeq ($(strip $(MTKCAM_OPT_LPNR)),yes)
ifeq ($(strip $(MTKCAM_OPT_LPNR_VER)),1.0)
LPNR_MODULE_VERSION               := 1.0
else ifeq ($(strip $(MTKCAM_OPT_LPNR_VER)),2.0)
LPNR_MODULE_VERSION               := 2.0
else ifeq ($(strip $(MTKCAM_OPT_LPNR_VER)),3.0)
LPNR_MODULE_VERSION               := 3.0
endif
endif


LPNR_HEADER_LIBRARIES := $(MTKCAM_INCLUDE_HEADER_LIB)
LPNR_HEADER_LIBRARIES += libmtkcam_core_headers
LPNR_HEADER_LIBRARIES += libcameracustom_headers
LPNR_HEADER_LIBRARIES += libutils_headers
LPNR_HEADER_LIBRARIES += liblog_headers
LPNR_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
#------------------------------------------------------------------------------
# Define share library.
#------------------------------------------------------------------------------
LPNR_SHARED_LIBS := libutils
LPNR_SHARED_LIBS += libcutils
# MTKCAM standard
LPNR_SHARED_LIBS += libmtkcam_stdutils # MTK cam standard library
LPNR_SHARED_LIBS += libmtkcam_imgbuf_v2
LPNR_SHARED_LIBS += liblog # log library since Android O
LPNR_SHARED_LIBS += libmtkcam_ulog
LPNR_SHARED_LIBS += libmtkcam.debugwrapper
# nvram
LPNR_SHARED_LIBS += libcameracustom
LPNR_SHARED_LIBS += libmtkcam_modulehelper
LPNR_SHARED_LIBS += libmtkcam_mapping_mgr

#LPNR_SHARED_LIBS += libcam.iopipe
LPNR_SHARED_LIBS += libimgsys_main
# For wokring buffer allocate
LPNR_SHARED_LIBS += libcam.feature_utils
LPNR_SHARED_LIBS += libmtkcam_metadata
# AOSP
#LPNR_SHARED_LIBS += libutils_headers libhardware_headers

#include $(call all-makefiles-under, $(LPNR_MODULE_VERSION))
include $(LOCAL_PATH)/$(LPNR_MODULE_VERSION)/Android.mk
