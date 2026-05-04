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

ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)
LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------

ISP7 := 1
ISP7S := 2
ISP7SP := 3
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6879 mt6895 mt6983))
    LSC_VER  := ISP7
    LSC_VER_NUM  := $(ISP7)
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886))
    LSC_VER  := ISP7S
    LSC_VER_NUM := $(ISP7S)
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6897 mt6989 mt6878))
    LSC_VER  := ISP7SP
    LSC_VER_NUM := $(ISP7SP)
else
    $(error "Unsupport platform $(MTKCAM_TARGET_BOARD_PLATFORM)")
endif

MTKCAM_ALGO_LSC_INCLUDE := $(MTK_PATH_SOURCE)/hardware/libcamera_feature/liblsc_lib/libcamalgo.lsc/$(MTKCAM_TARGET_BOARD_PLATFORM)/include

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/peripheralcontroller/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr/lsc_util
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr/lsc_util/lsc_tbl
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr/lsc_mtk
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr/lsc_mtk/$(LSC_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-custom/aaa/aaa/lsc

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ALGO_LSC_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ALGO_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_DRV_INCLUDE)

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/$(MTK_CAM_SW_VERSION)/debug_exif/cam
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa/debug_exif/aaa/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/ver2
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/custom
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libcommon_lib/lib3a.stat/v2_0/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libfdft_lib/libcamalgo.fdft/include
#For AEPlineTable.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc/custom/aaa

# isp tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/isp_tuning/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/isp_tuning/$(INTERPOLATION_FOLDER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation/isp_tuning/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation/isp_tuning/$(INTERPOLATION_FOLDER)

LOCAL_MODULE := liblscmgr_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

#-----------------------------------------------------------

include $(CLEAR_VARS)

LOCAL_SRC_FILES += lsc_mtk/LscTsf.cpp
LOCAL_SRC_FILES += lsc_mtk/LscMgr.cpp

LOCAL_SRC_FILES += lsc_mtk/LscMgrImp.cpp
LOCAL_SRC_FILES += lsc_mtk/LscMgrImp_cal.cpp

LOCAL_SRC_FILES += lsc_mtk/TsfImp.cpp
LOCAL_SRC_FILES += lsc_mtk/TsfInputStat.cpp
LOCAL_SRC_FILES += lsc_mtk/LscMgrAsst.cpp
LOCAL_SRC_FILES += lsc_mtk/$(LSC_VER)/LscMgrAsstDep.cpp

LOCAL_SRC_FILES += lsc_mtk/LscTuningProvider.cpp
LOCAL_SRC_FILES += lsc_mtk/LscDataPool.cpp

LOCAL_SRC_FILES += lsc_api/LscMgrApi.cpp
LOCAL_SRC_FILES += lsc_api/LscMgrApiProcess.cpp
LOCAL_SRC_FILES += lsc_api/LscMgrMTK.cpp
LOCAL_SRC_FILES += lsc_api/LscMgrCustom.cpp
LOCAL_SRC_FILES += lsc_api/LscMgrCustomUtil.cpp

LOCAL_SRC_FILES += lsc_test/LscMgrApiTest.cpp
LOCAL_SRC_FILES += lsc_test/PrepareLscTestData.cpp

LOCAL_SRC_FILES += lsc_util/SensorInfoUtil.cpp
LOCAL_SRC_FILES += lsc_util/ShadingLinkUtil.cpp

$(info andy TOP=$(TOP), LSC_VER_NUM=$(LSC_VER_NUM), LSC_VER=$(LSC_VER), MTK_PATH_SOURCE=$(MTK_PATH_SOURCE), LOCAL_PATH=$(LOCAL_PATH), LOCAL_SRC_FILES=$(LOCAL_SRC_FILES), MTKCAM_PATH_CUSTOM_PLATFORM=$(MTKCAM_PATH_CUSTOM_PLATFORM))

# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt8195)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
# MTKCAM_RGBW_EN
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886 mt6897 mt6989 mt6878))
    LOCAL_CFLAGS += -DMTKCAM_RGBW_EN
endif

LOCAL_CFLAGS += -DCAM3_3A_IP_BASE=$(MTKCAM_IS_IP_BASE)
LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

ifneq (,$(filter $(strip $(ISPHAL_MAJOR_VER)), v2 v3))
    $(info "lsc ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) skip Werror")
else
    $(info "lsc ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) use Werror")
    LOCAL_CFLAGS += -Werror
    LOCAL_CFLAGS += -ferror-limit=0
endif

LOCAL_CFLAGS += -DISP7=$(ISP7)
LOCAL_CFLAGS += -DISP7S=$(ISP7S)
LOCAL_CFLAGS += -DISP7SP=$(ISP7SP)
LOCAL_CFLAGS += -DLSC_VER=$(LSC_VER_NUM)
# #----------------------- Link Library ------------------------------------

LOCAL_HEADER_LIBRARIES += liblscmgr_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_SHARED_LIBRARIES += libutils

LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.lsctbl.v4l2
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
# tuning data provider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
LOCAL_SHARED_LIBRARIES += lib3a.custom.shading.flow
# CTM
LOCAL_SHARED_LIBRARIES += libmtkcam_taskmgr
LOCAL_SHARED_LIBRARIES += libcam.peripheralcontroller

LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers

ifneq ("$(wildcard $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/liblsc_lib/libcamalgo.lsc/$(MTKCAM_TARGET_BOARD_PLATFORM)/arm/libcamalgo.lsc.so)","")
    LOCAL_SHARED_LIBRARIES += libcamalgo.lsc
else
    LOCAL_SHARED_LIBRARIES += libcamalgo
endif

LOCAL_HEADER_LIBRARIES += libmtkcam_aaa_tils_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers
# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.lscMgrApi
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

include $(MTKCAM_SHARED_LIBRARY)
#-----------------------------------------------------------
include $(CLEAR_VARS)
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr/lsc_util/lsc_tbl/Android.mk
$(info andy TOP=$(TOP), MTK_PATH_SOURCE=$(MTK_PATH_SOURCE), LOCAL_PATH=$(LOCAL_PATH), LOCAL_SRC_FILES=$(LOCAL_SRC_FILES))
endif
