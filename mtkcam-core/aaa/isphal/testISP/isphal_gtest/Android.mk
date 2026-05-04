#
# iotest
#
LOCAL_PATH := $(call my-dir)

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6897 mt6989 mt6878))
################################################################################
# Header Library
################################################################################
include $(CLEAR_VARS)
#--------------------------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

# camera_vendor_tags.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/system/media/camera/include
# camera Hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_ROOT)/frameworks/av/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_COMMON)/hal/inc

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/mtkcam
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/cam
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/camera_3a
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/camera/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/camera_3a/inc

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/system/media/camera/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/device/mediatek/vendor/camera/kernel-headers
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/kernel/imgsensor/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc/camera_feature
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera


LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera_3a/inc


LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/external/aee/binary/inc

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libccu_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/ver1/include
#For AEPlineTable.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/custom
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc/custom/aaa
#For BuildInTypes.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include

#-----------------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/include
#-----------------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libcommon_lib/lib3a.stat/v2_0/include/

# v4l2 -----------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/testISP/isphal_gtest/$(MTKCAM_TARGET_BOARD_PLATFORM)/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/0/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/mtk/isphalimp/v2
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include

#for 3a ISP common interfaces
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa

#for 3a
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/peripheralcontroller/include/

#for ledacy driver header
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/v2/0/regs/

#for metadata helper
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0
#--------------------------------------------------------------------------
LOCAL_MODULE := libcam_isphal_gtest_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#--------------------------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# ISPHAL GTEST Library
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk
#-----------------------------------------------------------

$(info "==============v4l2======isp_hal==GTEST========================")
$(info "LOCAL_PATH $(LOCAL_PATH)")
$(info "META_BUF_PLATFORM="$(META_BUF_PLATFORM))
$(info "MTK_PATH_CUSTOM_PLATFORM="$(MTK_PATH_CUSTOM_PLATFORM))
$(info "MTKCAM_TARGET_BOARD_PLATFORM="$(MTKCAM_TARGET_BOARD_PLATFORM))
$(info "==============v4l2======isp_hal==GTEST========================")

#-----------------------------------------------------------
#  Source Code
#-----------------------------------------------------------
LOCAL_SRC_FILES := $(MTKCAM_TARGET_BOARD_PLATFORM)/gtest.cpp
LOCAL_SRC_FILES += $(MTKCAM_TARGET_BOARD_PLATFORM)/checkRule.cpp
LOCAL_SRC_FILES += $(MTKCAM_TARGET_BOARD_PLATFORM)/getDefault.cpp

#-----------------------------------------------------------
#  CFLAGS
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

ifeq ($(BUILD_MTK_LDVT),yes)
LOCAL_CFLAGS += -DUSING_MTK_LDVT
endif

ifeq ($(TARGET_BUILD_VARIANT), user)
MTKCAM_LOGENABLE_DEFAULT   := 0
else
MTKCAM_LOGENABLE_DEFAULT   := 1
endif
LOCAL_CFLAGS += -DMTKCAM_LOGENABLE_DEFAULT=$(MTKCAM_LOGENABLE_DEFAULT)

#-----------------------------------------------------------
#  Libraries
#-----------------------------------------------------------
# vector
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libcam.tuningcachemgr
LOCAL_SHARED_LIBRARIES += libcutils libutils
LOCAL_SHARED_LIBRARIES += liblog libmtkcam_ulog libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.isptuning.v4l2

ifneq ($(BUILD_MTK_LDVT),yes)
    LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
endif

# dynamic algo lib
LOCAL_SHARED_LIBRARIES += libaaa_ltm lib3a.stat

# google test
LOCAL_STATIC_LIBRARIES += libgtest libgtest_main

# interpreter
LOCAL_STATIC_LIBRARIES += libispinterpreter_mtkcam

#-----------------------------------------------------------
#  Headers
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_cache_mgr_v4l2_headers libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam_isphal_gtest_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

#--------------------------------------------------------------------------
LOCAL_MODULE := HalISP_V4L2_GTEST
LOCAL_MODULE_CLASS := NATIVE_TESTS
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := 64
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := tests
LOCAL_PRELINK_MODULE := false
#--------------------------------------------------------------------------

###############################################################################
#       libmtkcam.ndd.gen_tool_headers
###############################################################################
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

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_INTERMEDIATES)
endif

#
include $(MTKCAM_BUILD_NATIVE_TEST)
endif
#
#include $(call all-makefiles-under,$(LOCAL_PATH))
