# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.
#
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

# -----------------------------------------------------------------------------
# Header Library
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam.tuning_utils_headers

LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)

include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

#-----------------------------------------------------------
LOCAL_SRC_FILES += FileReadRule.cpp
LOCAL_SRC_FILES += FileDumpNamingHint.cpp
LOCAL_SRC_FILES += CommonRule.cpp
LOCAL_SRC_FILES += genFileName_HW_AAO.cpp
LOCAL_SRC_FILES += genFileName_JPG.cpp
LOCAL_SRC_FILES += genFileName_LCSO.cpp
LOCAL_SRC_FILES += genFileName_LSC2.cpp
LOCAL_SRC_FILES += genFileName_LSC.cpp
LOCAL_SRC_FILES += genFileName_TSF.cpp
LOCAL_SRC_FILES += genFileName_RAW.cpp
LOCAL_SRC_FILES += genFileName_Reg.cpp
LOCAL_SRC_FILES += genFileName_TUNING.cpp
LOCAL_SRC_FILES += genFileName_YUV.cpp
LOCAL_SRC_FILES += genFileName_VSDOF_BUFFER.cpp
LOCAL_SRC_FILES += genFileName_YNR_FD_TBL.cpp
LOCAL_SRC_FILES += genFileName_YNR_INT_TBL.cpp
LOCAL_SRC_FILES += genFileName_YNR_ALPHA_MAP.cpp
LOCAL_SRC_FILES += genFileName_DCESO.cpp
LOCAL_SRC_FILES += genFileName_LTMSO.cpp
LOCAL_SRC_FILES += genFileName_LTM_CURVE.cpp
LOCAL_SRC_FILES += genFileName_BPC_TBL.cpp
LOCAL_SRC_FILES += genFileName_face_info.cpp
LOCAL_SRC_FILES += genFileName_FD_data.cpp
LOCAL_SRC_FILES += genFileName_LCESHO.cpp
LOCAL_SRC_FILES += genFileName_MSS_REG.cpp
LOCAL_SRC_FILES += genFileName_MFB_REG.cpp
LOCAL_SRC_FILES += genFileName_P2_REG.cpp
LOCAL_SRC_FILES += genFileName_AISA.cpp
LOCAL_SRC_FILES += genFileName_AIGA.cpp
LOCAL_SRC_FILES += ScenarioRecorder/ScenarioRecorder.cpp
LOCAL_SRC_FILES += ScenarioRecorder/ConvertToStringTable.cpp
LOCAL_SRC_FILES += ndd/ndd.cpp
LOCAL_SRC_FILES += ndd/ndd_autogen.cpp
LOCAL_SRC_FILES += odt/odt.cpp
LOCAL_SRC_FILES += MappinginfoConverter/MappinginfoConverter.cpp
#------------------------------------------------------------------------------
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6735 mt6737t))
    ISP_PROFILE_HEADER_PATH    := $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/D1/inc
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6735m mt6737 mt6737m))
    ISP_PROFILE_HEADER_PATH    := $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/D2/inc
else
    ISP_PROFILE_HEADER_PATH    := $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
endif
LOCAL_C_INCLUDES += $(MTKCAM_C_INCLUDES)
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_C_INCLUDES += $(ISP_PROFILE_HEADER_PATH)
#------------------------------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
MTK_DP_VERSION := 0
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6771)
    MTK_DP_VERSION := 5
endif
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6775)
    MTK_DP_VERSION := 6
endif
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6765)
    MTK_DP_VERSION := 4
endif
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6768)
    MTK_DP_VERSION := 4
endif
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6779)
    MTK_DP_VERSION := 9
endif
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6763)
    MTK_DP_VERSION := 3
endif
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6885)
    MTK_DP_VERSION := 10
endif
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6873)
    MTK_DP_VERSION := 11
endif

LOCAL_CFLAGS += -DMTK_DP_VERSION=$(MTK_DP_VERSION)
LOCAL_CFLAGS += -DPLATFORM_ID=$(subst mt,,$(MTKCAM_TARGET_BOARD_PLATFORM))

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
LOCAL_CFLAGS += -Wno-c++20-extensions
#-----------------------------------------------------------
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libmtkcam_tuning_utils
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.tuning_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam.ndd.limit
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper

###############################################################################
#       libmtkcam.ndd.gen_tool_headers
###############################################################################
ifeq ($(MTK_GENERIC_HAL),yes)
LOCAL_INTERMEDIATES         := $(call intermediates-dir-for,$(LOCAL_MODULE_CLASS),$(LOCAL_MODULE).$(MTKCAM_TARGET_BOARD_PLATFORM))
else
LOCAL_INTERMEDIATES         := $(call local-intermediates-dir)
endif
LOCAL_GEN_TOOL              := $(LOCAL_PATH)/enum2str
LOCAL_STAGE_STR_ARRAY       := $(LOCAL_INTERMEDIATES)/EStage_string.h
LOCAL_FEATURE_STR_ARRAY     := $(LOCAL_INTERMEDIATES)/EFeature_string.h
LOCAL_ACTION_STR_ARRAY      := $(LOCAL_INTERMEDIATES)/EAction_string.h
LOCAL_FLASH_STR_ARRAY       := $(LOCAL_INTERMEDIATES)/EFlash_string.h
LOCAL_APP_STR_ARRAY       := $(LOCAL_INTERMEDIATES)/EApp_string.h
LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ESensorFeature_string.h
LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ECustomFeature_string.h
LOCAL_SENSOR_MODE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ESensorMode_string.h

ifndef UNLINK_CSV_HEADER
UNLINK_CSV_HEADER := no
endif
ifeq ($(UNLINK_CSV_HEADER), yes)
DB_EXT_HEADER_PATH := $(MTK_PATH_SOURCE)/custom/$(MTKCAM_TARGET_BOARD_PLATFORM)/hal/inc
DB_MODULE_HEADER_PATH := $(MTK_PATH_SOURCE)/custom/$(MTKCAM_TARGET_BOARD_PLATFORM)/hal/inc
else
DB_EXT_HEADER_PATH := $(call intermediates-dir-for,ETC,ParameterDB.$(MTKCAM_TARGET_BOARD_PLATFORM))
DB_MODULE_HEADER_PATH := $(call intermediates-dir-for,ETC,ISP_info.$(MTKCAM_TARGET_BOARD_PLATFORM))
endif
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886 mt6897 mt6989 mt6878))
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_str_def.h
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6779 mt6883 mt6885 mt6873 mt6853 mt8195 mt6983 mt6879 mt6895))
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6771 mt6775))
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
else
	LOCAL_MODULE_HEADER := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
endif

LOCAL_DB_MODULE_ARRAY      := $(LOCAL_INTERMEDIATES)/EDBModule_string.h
LOCAL_DB_MODULE_HEADER    := $(DB_MODULE_HEADER_PATH)/tuning_mapping/cam_idx_struct_module.h

# set local option
$(LOCAL_DB_MODULE_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_DB_MODULE_ARRAY):LOCAL_DB_MODULE_HEADER:=$(LOCAL_DB_MODULE_HEADER)
$(LOCAL_DB_MODULE_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_STAGE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_STAGE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_FEATURE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_FEATURE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_ACTION_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_ACTION_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_FLASH_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_FLASH_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_APP_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_APP_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)

$(LOCAL_DB_MODULE_ARRAY): $(LOCAL_DB_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_DB_MODULE_HEADER) EModuleDB_ strEModuleDB > $@ || { rm $@; exit -1; }
$(LOCAL_STAGE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EStage_ strEStage > $@ || { rm $@; exit -1; }
$(LOCAL_FEATURE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EFeature_ strEFeature > $@ || { rm $@; exit -1; }
$(LOCAL_ACTION_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EAction_ strEAction > $@ || { rm $@; exit -1; }
$(LOCAL_FLASH_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EFlash_ strEFlash > $@ || { rm $@; exit -1; }
$(LOCAL_APP_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EApp_ strEApp > $@ || { rm $@; exit -1; }
$(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ESensorFeature_ strESensorFeature > $@ || { rm $@; exit -1; }
$(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ECustomFeature_ strECustomFeature > $@ || { rm $@; exit -1; }
$(LOCAL_SENSOR_MODE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ESensorMode_ strESensorMode > $@ || { rm $@; exit -1; }

LOCAL_GENERATED_SOURCES += $(LOCAL_APP_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_STAGE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_FEATURE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_ACTION_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_DB_MODULE_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_FLASH_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_SENSOR_FEATURE_MODE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_CUSTOM_TUNING_HINT_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_SENSOR_MODE_STR_ARRAY)
#-----------------------------------------------------------
ifeq ($(MTK_GENERIC_HAL),yes)
LOCAL_INTERMEDIATES         := $(call intermediates-dir-for,$(LOCAL_MODULE_CLASS),$(LOCAL_MODULE).$(MTKCAM_TARGET_BOARD_PLATFORM))
else
LOCAL_INTERMEDIATES         := $(call local-intermediates-dir)
endif
LOCAL_GEN_TOOL              := $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/enum2str
LOCAL_ISP_PROFILE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EIspProfile_string.h
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
    LOCAL_ISP_PROFILE_HEADER    := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
endif

$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_ISP_PROFILE_HEADER:=$(LOCAL_ISP_PROFILE_HEADER)
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)

$(LOCAL_ISP_PROFILE_STR_ARRAY): $(LOCAL_ISP_PROFILE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_ISP_PROFILE_HEADER) EIspProfile_ strEIspProfile > $@ || { rm $@; exit -1; }

LOCAL_GENERATED_SOURCES += $(LOCAL_ISP_PROFILE_STR_ARRAY)
LOCAL_C_INCLUDES += $(LOCAL_INTERMEDIATES)

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# LOCAL_MODULE := libmtkcam.ndd.limit
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += ndd/ndd_limit_speed.cpp

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
LOCAL_CFLAGS += -Wno-c++20-extensions
# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam.tuning_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
# android library
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
# #-----------------------------------------------------------
LOCAL_MODULE := libmtkcam.ndd.limit
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
