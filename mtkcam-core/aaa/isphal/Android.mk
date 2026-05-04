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
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-android/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include/public
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/peripheralcontroller/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-halif/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal/aaa_hal/platform/$(MTKCAM_AAA_HAL_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal/aaa_hal/platform/$(MTKCAM_AAA_HAL_PLATFORM)/$(MTKCAM_TARGET_BOARD_PLATFORM)

#ion buffer flush
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-android/utils/isphal/include

#for refine function
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawb_v2_lib/v2_0/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/crossbuild/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/device/mediatek/vendor/camera/kernel-headers

LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libmtkcam_android_headers

LOCAL_MODULE := libisphal_headers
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
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk

MTKCAM_ISP_HAL_PATH   := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal

$(info "==============v4l2======isp_hal============================")
$(info "LOCAL_PATH $(LOCAL_PATH)")
$(info "HALISP MTKCAM_AAA_PLATFORM=$(MTKCAM_AAA_PLATFORM)")
$(info "HALISP MTKCAM_DRV_INCLUDE=$(MTKCAM_DRV_INCLUDE)")
$(info "MTKCAM_PATH_CUSTOM_PLATFORM="$(MTKCAM_PATH_CUSTOM_PLATFORM))
$(info "ISPHAL_EP_ENABLE"=$(ISPHAL_EP_ENABLE))
$(info "ISPHAL_MAJOR_VER"=$(ISPHAL_MAJOR_VER))
$(info "==============v4l2======isp_hal============================")

#-----------------------------------------------------------
LOCAL_SRC_FILES += src/$(ISPHAL_MAJOR_VER)/HalIspAdatperImpBase.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -fexceptions
LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT

ifneq (,$(filter $(strip $(ISPHAL_MAJOR_VER)), v2 v3))
    $(info "isp ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) skip Werror")
else
    $(info "isp ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) use Werror")
    LOCAL_CFLAGS += -Werror
    LOCAL_CFLAGS += -ferror-limit=0
endif

#for user_load judgment
ifeq ($(TARGET_BUILD_VARIANT), user)
LOCAL_CFLAGS += -DIS_BUILD_USER=1
else
LOCAL_CFLAGS += -DIS_BUILD_USER=0
endif

# Sandbox IPC
LOCAL_CFLAGS += -DMTK_ISP_IPC
ifeq ($(ISPHAL_MAJOR_VER),v1)
  LOCAL_CFLAGS += -DHAL_ISP_VERSION_V_1_0
else
  LOCAL_CFLAGS += -DHAL_ISP_VERSION_V_2_0
endif

ifeq ($(ISPHAL_EP_ENABLE),yes)
$(info FAKE_SENSOR is enable in halisp v4l2)
LOCAL_CFLAGS += -DISPHAL_FAKE_SENSOR
endif

ifeq ($(ISPHAL_SPEED_UP_LAUNCH),yes)
$(info ISPHAL_SPEED_UP_LAUNCH is enable)
LOCAL_CFLAGS += -DISPHAL_SPEED_UP_LAUNCH
endif

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libisphalplugin_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += liblscmgr_headers

ifeq "yes" "$(strip $(MTK_ION_SUPPORT))"
LOCAL_HEADER_LIBRARIES += libmtkcam_buffer_flush
endif

# Sandbox IPC
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers
LOCAL_HEADER_LIBRARIES += libcam_ipc_halisp_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_dummy_headers

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcutils libutils liblog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.halisp.plugin
LOCAL_SHARED_LIBRARIES += libmtkcam_halisp_custom
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_STATIC_LIBRARIES += libmtkcam_metadata.container
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libcam.halisp.TopCtrlMgr
LOCAL_SHARED_LIBRARIES += libcam.peripheralcontroller
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lscMgrApi
# HalIspImp
LOCAL_SHARED_LIBRARIES += libcam.halisp.imp.v4l2
#libispfeature
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
# stat
LOCAL_SHARED_LIBRARIES += lib3a.stat
# fd transfer
LOCAL_SHARED_LIBRARIES += libmtkcam_fdWarpConvert

# Sandbox IPC
#LOCAL_SHARED_LIBRARIES += libcam_ipc_halisp_client

LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
ifeq "yes" "$(strip $(MTK_ION_SUPPORT))"
LOCAL_SHARED_LIBRARIES += libmtkcam_buffer_flush
endif

#static metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.dng

#-----------------------------------------------------------
LOCAL_MODULE := libcam.halisp.v4l2
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_CFLAGS += -DUSING_MTK_LDVT
    LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/ldvt/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
    LOCAL_C_INCLUDES += $(TOP)/$(MTKCAM_INCLUDE)
    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
endif
#-----------------------------------------------------------

#-----------------------------------------------------------
LOCAL_INTERMEDIATES         := $(call local-intermediates-dir)
LOCAL_GEN_TOOL              := $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/enum2str
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
    DB_EXT_HEADER_PATH := $(call intermediates-dir-for,ETC,ParameterDB.$(MTKCAM_TARGET_BOARD_PLATFORM))
    LOCAL_ISP_PROFILE_HEADER    := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
endif
LOCAL_ISP_PROFILE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EIspProfile_string.h

# set local option
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_ISP_PROFILE_HEADER:=$(LOCAL_ISP_PROFILE_HEADER)
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)

$(LOCAL_ISP_PROFILE_STR_ARRAY): $(LOCAL_ISP_PROFILE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_ISP_PROFILE_HEADER) EIspProfile_ strEIspProfile > $@ || { rm $@; exit -1; }

LOCAL_GENERATED_SOURCES += $(LOCAL_ISP_PROFILE_STR_ARRAY)
LOCAL_C_INCLUDES += $(LOCAL_INTERMEDIATES)

#-----------------------------------------------------------
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
#LOCAL_INTERMEDIATES         := $(call local-intermediates-dir)
#LOCAL_GEN_TOOL              := $(LOCAL_PATH)/enum2str
LOCAL_MODULE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EModule_string.h
LOCAL_APP_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EApp_string.h
#LOCAL_ISP_PROFILE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EIspProfile_string.h
LOCAL_SENSOR_MODE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ESensorMode_string.h

DB_EXT_HEADER_PATH := $(call intermediates-dir-for,ETC,ParameterDB.$(MTKCAM_TARGET_BOARD_PLATFORM))
LOCAL_MODULE_HEADER    := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h

# set local option
$(LOCAL_MODULE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_MODULE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_APP_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_APP_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)

$(LOCAL_MODULE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EModule_ strEModule > $@ || { rm $@; exit -1; }
$(LOCAL_APP_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EApp_ strEApp > $@ || { rm $@; exit -1; }
#$(LOCAL_ISP_PROFILE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
#	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EIspProfile_ strEIspProfile > $@ || { rm $@; exit -1; }
$(LOCAL_SENSOR_MODE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ESensorMode_ strESensorMode > $@ || { rm $@; exit -1; }

LOCAL_GENERATED_SOURCES += $(LOCAL_MODULE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_APP_STR_ARRAY)
#LOCAL_GENERATED_SOURCES += $(LOCAL_ISP_PROFILE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_SENSOR_MODE_STR_ARRAY)
#LOCAL_C_INCLUDES += $(LOCAL_INTERMEDIATES)
endif
#-----------------------------------------------------------

include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)
include $(call all-makefiles-under,$(LOCAL_PATH))
endif
