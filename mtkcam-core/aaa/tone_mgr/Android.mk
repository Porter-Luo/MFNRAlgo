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
LOCAL_PATH:= $(call my-dir)

################################################################################
# TONE MGR Header
################################################################################
include $(CLEAR_VARS)
#--------------------------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include/fw_me
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/tone_mgr/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/tone_mgr/$(ISPHAL_MAJOR_VER)/tone_mgr_if
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/tone_mgr/$(ISPHAL_MAJOR_VER)/tone_sync_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/tone_mgr/$(ISPHAL_MAJOR_VER)/ltm_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/tone_mgr/$(ISPHAL_MAJOR_VER)/me_tcy_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/tone_mgr/$(ISPHAL_MAJOR_VER)/fw_me
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += mtkcam_interfaces_headers
# custom
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libltm_v2_lib/libaaa_ltm/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
#--------------------------------------------------------------------------
LOCAL_MODULE := libcam_tone_mgr_v4l2_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#--------------------------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# FW ME TCY Library
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk
$(info Build Fw Me Tcy Libraries)
#-----------------------------------------------------------
#  Source Code
#-----------------------------------------------------------
LOCAL_SRC_FILES += $(ISPHAL_MAJOR_VER)/fw_me/isp7_fw_me_tcy_dll.cpp
#-----------------------------------------------------------
#  CFLAGS
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
#-----------------------------------------------------------
#  Libraries
#-----------------------------------------------------------
# utils
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
#-----------------------------------------------------------
#  Headers
#-----------------------------------------------------------
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
#--------------------------------------------------------------------------
LOCAL_MODULE := libcam.fw_me_tcy
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#--------------------------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# TONE MGR Library
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk
#-----------------------------------------------------------
#  Source Code
#-----------------------------------------------------------
LOCAL_SRC_FILES += $(ISPHAL_MAJOR_VER)/tone_mgr_if/tone_mgr_if.cpp
LOCAL_SRC_FILES += $(ISPHAL_MAJOR_VER)/tone_sync_mgr/tone_sync_mgr.cpp
LOCAL_SRC_FILES += $(ISPHAL_MAJOR_VER)/ltm_mgr/ltm_mgr.cpp
LOCAL_SRC_FILES += $(ISPHAL_MAJOR_VER)/me_tcy_mgr/me_tcy_mgr.cpp
#-----------------------------------------------------------
#  CFLAGS
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_CFLAGS += -DISP_VER=\"$(ISPHAL_MAJOR_VER)\"

ifneq (,$(filter $(strip $(ISPHAL_MAJOR_VER)), v2 v3))
    $(info "tone ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) skip Werror")
else
    $(info "tone ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) use Werror")
    LOCAL_CFLAGS += -Werror
    LOCAL_CFLAGS += -ferror-limit=0
    LOCAL_CFLAGS += -Wno-macro-redefined
endif
#-----------------------------------------------------------
#  Libraries
#-----------------------------------------------------------
# utils
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libalgo.aosp.log
# stat
LOCAL_SHARED_LIBRARIES += lib3a.stat
# dynamic algo lib
LOCAL_SHARED_LIBRARIES += libaaa_ltm libaaa_toneutil
LOCAL_SHARED_LIBRARIES += libcam.fw_me_tcy
# SW2HW interpreter
LOCAL_SHARED_LIBRARIES += libispinterpreter_mtkcam
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
# tuning data provider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
#-----------------------------------------------------------
#  Headers
#-----------------------------------------------------------
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libispinterpreter_mtkcam_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libcameracustom.isp.headers
LOCAL_HEADER_LIBRARIES += libhalIspcomon_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
#--------------------------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.v3.tone.mgr.v4l2
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#--------------------------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
