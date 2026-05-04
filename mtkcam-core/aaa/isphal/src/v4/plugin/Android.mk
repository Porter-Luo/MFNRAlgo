# Copyright (C) 2008 The Android Open Source Project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
################################################################################
#
################################################################################
LOCAL_PATH := $(call my-dir)

################################################################################
# libisphal_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/isp/7/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal/aaa_hal/platform/$(MTKCAM_AAA_HAL_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal/aaa_hal/platform/$(MTKCAM_AAA_HAL_PLATFORM)/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/plugin/$(ISPHAL_MAJOR_VER)/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libcommon_lib/lib3a.stat/v2_0/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)

LOCAL_MODULE := libisphalplugin_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# libcam.halisp.v4l2
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk

MTKCAM_ISP_HAL_PATH   := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal

$(info "==============v4l2======isp_hal_plugin=====================")
$(info "LOCAL_PATH $(LOCAL_PATH)")
$(info "MTKCAM_AAA_PLATFORM=$(MTKCAM_AAA_PLATFORM)")
$(info "MTKCAM_PATH_CUSTOM_PLATFORM="$(MTKCAM_PATH_CUSTOM_PLATFORM))
$(info "MTKCAM_TARGET_BOARD_PLATFORM="$(MTKCAM_TARGET_BOARD_PLATFORM))
$(info "==============v4l2======isp_hal_plugin=====================")

#-----------------------------------------------------------
LOCAL_SRC_FILES += PluginNotifierImp.cpp
LOCAL_SRC_FILES += HalIspPluginBase.cpp
LOCAL_SRC_FILES += HalIspPluginMfnr.cpp
LOCAL_SRC_FILES += HalIspPluginAicapture.cpp
LOCAL_SRC_FILES += HalIspPluginIdentityCapture.cpp
LOCAL_SRC_FILES += HalIspPluginPreisp.cpp
LOCAL_SRC_FILES += HalIspPluginRclmSetting.cpp
LOCAL_SRC_FILES += HalIspPluginEVBrighten.cpp
LOCAL_SRC_FILES += HalIspPluginEVComp.cpp

ifneq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6878)
LOCAL_SRC_FILES += HalIspPluginVsdof.cpp
LOCAL_SRC_FILES += HalIspPluginAiseg.cpp
endif

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0

-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/modulecfg_$(MTKCAM_TARGET_BOARD_PLATFORM).mk
LOCAL_CFLAGS += -DEN_WPE_E1C=$(EN_WPE_E1C)

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libisphalplugin_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += liblscmgr_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcutils libutils liblog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_STATIC_LIBRARIES += libmtkcam_metadata.container
# HalIspImp
LOCAL_SHARED_LIBRARIES += libcam.halisp.imp.v4l2
#libispfeature
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider

LOCAL_SHARED_LIBRARIES += libispfeature_mtkcam.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lscMgrApi libcam.hal3a.v3.lsctbl.v4l2

# StereoSizeProvider
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider

LOCAL_SHARED_LIBRARIES += libmtkcam_metastore

#-----------------------------------------------------------
LOCAL_MODULE := libcam.halisp.plugin
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------

#-----------------------------------------------------------

include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)
include $(call all-makefiles-under,$(LOCAL_PATH))
endif
