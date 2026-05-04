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
# libcameracustom_camera_db_ext
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk
#-----------------------------------------------------------


ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886 mt6897 mt6989 mt6878))
	BUILD_VERSION = 3.0
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6779 mt6883 mt6885 mt6873 mt6853 mt8195 mt6983 mt6879 mt6895))
	BUILD_VERSION = 2.0
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6771 mt6775))
	BUILD_VERSION = 1.0
else
	BUILD_VERSION = 1.0
endif

LOCAL_SRC_FILES += $(BUILD_VERSION)/cam_idx_struct_str.cpp
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcustom_hal_headers
#-----------------------------------------------------------
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libcameracustom_camera_db_ext
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

include $(MTKCAM_SHARED_LIBRARY)
################################################################################
#
################################################################################

################################################################################
# lib_idxmgr_impl_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886 mt6897 mt6989 mt6878))
	BUILD_VERSION = 3.0
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6779 mt6883 mt6885 mt6873 mt6853 mt8195 mt6983 mt6879 mt6895))
	BUILD_VERSION = 2.0
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6771 mt6775))
	BUILD_VERSION = 1.0
else
	BUILD_VERSION = 1.0
endif

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/utils/mapping_mgr/$(BUILD_VERSION)/

LOCAL_MODULE := lib_idxmgr_impl_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk
#-----------------------------------------------------------

ifndef UNLINK_CSV_HEADER
UNLINK_CSV_HEADER := no
endif
ifeq ($(UNLINK_CSV_HEADER), yes)
DB_EXT_HEADER_PATH := $(MTK_PATH_SOURCE)/custom/$(MTKCAM_TARGET_BOARD_PLATFORM)/hal/inc
else
DB_EXT_HEADER_PATH := $(call intermediates-dir-for,ETC,ParameterDB.$(MTKCAM_TARGET_BOARD_PLATFORM))
endif
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886 mt6897 mt6989 mt6878))
	BUILD_VERSION = 3.0
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_str_def.h
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6779 mt6883 mt6885 mt6873 mt6853 mt8195 mt6983 mt6879 mt6895))
	BUILD_VERSION = 2.0
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6771 mt6775))
	BUILD_VERSION = 1.0
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
else
	BUILD_VERSION = 1.0
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
endif

LOCAL_SRC_FILES += $(BUILD_VERSION)/cam_idx_mgr.cpp
# LOCAL_SRC_FILES += nvram_ut.cpp

ifneq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_SRC_FILES += idx_cache/v1/idx_cache.cpp
else
LOCAL_SRC_FILES += idx_cache/v2/idx_cache.cpp
endif
#------------------ip base new include path-----------------------
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include

#-----------------------------------------------------------
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/custom
# LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
# LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
# LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
# LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/ver1
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers libcameracustom_camera_db_ext

ifneq (,$(filter $(strip $(MTKCAM_AAA_PLATFORM)), isp_6s))
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers aaa_utils_common_includes
endif

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

# FPGA EP USE
ifeq ($(ISPHAL_EP_ENABLE),yes)
LOCAL_CFLAGS += -DISP_HAL_MT6983
endif

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)

ifneq (,$(filter $(strip $(ISPHAL_MAJOR_VER)), v2 v3))
    $(info "mapping mgr ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) skip Werror")
else
    $(info "mapping mgr ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) use Werror")
    LOCAL_CFLAGS += -Werror
    LOCAL_CFLAGS += -ferror-limit=0
endif

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6771 mt6779 mt6785 mt6883 mt6885 mt6873 mt6853))
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
endif
LOCAL_STATIC_LIBRARIES +=
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam_grallocutils
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += lib3a.awb.core
LOCAL_SHARED_LIBRARIES += lib3a.af.core
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils

LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2

# LOCAL_HEADER_LIBRARIES += libhardware_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers libisphal_headers libcam_tuning_cache_mgr_v4l2_headers libmtkcam.tuning_utils_headers libcameracustom_camera_db_ext
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libcameracustom_camera_db_ext
#-----------------------------------------------------------
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libmtkcam_mapping_mgr
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
ifeq ($(MTK_GENERIC_HAL),yes)
LOCAL_INTERMEDIATES         := $(call intermediates-dir-for,$(LOCAL_MODULE_CLASS),$(LOCAL_MODULE).$(MTKCAM_TARGET_BOARD_PLATFORM))
else
LOCAL_INTERMEDIATES         := $(call local-intermediates-dir)
endif
LOCAL_GEN_TOOL              := $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/enum2str
LOCAL_MODULE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EModule_string.h
LOCAL_APP_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EApp_string.h
LOCAL_ISP_PROFILE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EIspProfile_string.h
LOCAL_SENSOR_MODE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ESensorMode_string.h

LOCAL_FEATURE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EFeature_string.h
LOCAL_STAGE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EStage_string.h
LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ESensorFeature_string.h
LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ECustomFeature_string.h

# set local option
$(LOCAL_MODULE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_MODULE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_APP_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_APP_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_FEATURE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_FEATURE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_STAGE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_STAGE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)

$(LOCAL_MODULE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EModule_ strEModule > $@ || { rm $@; exit -1; }
$(LOCAL_APP_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EApp_ strEApp > $@ || { rm $@; exit -1; }
$(LOCAL_ISP_PROFILE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EIspProfile_ strEIspProfile > $@ || { rm $@; exit -1; }
$(LOCAL_SENSOR_MODE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ESensorMode_ strESensorMode > $@ || { rm $@; exit -1; }

$(LOCAL_FEATURE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EFeature_ strEFeature > $@ || { rm $@; exit -1; }
$(LOCAL_STAGE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EStage_ strEStage > $@ || { rm $@; exit -1; }
$(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ESensorFeature_ strESensorFeature > $@ || { rm $@; exit -1; }
$(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ECustomFeature_ strECustomFeature > $@ || { rm $@; exit -1; }

LOCAL_GENERATED_SOURCES += $(LOCAL_MODULE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_APP_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_ISP_PROFILE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_SENSOR_MODE_STR_ARRAY)

LOCAL_GENERATED_SOURCES += $(LOCAL_FEATURE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_STAGE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY)

LOCAL_C_INCLUDES += $(LOCAL_INTERMEDIATES)
endif

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)
include $(call all-makefiles-under,$(LOCAL_PATH))
