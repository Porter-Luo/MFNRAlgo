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

include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
MTKCAM_3A_PATH        := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/
RELATIVE_PATH_MTKCAM_3A_COMMON  := ../
LOCAL_EXPORT_C_INCLUDE_DIRS := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_DRV_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ACDK)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ALGO_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libfdft_lib/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_C_INCLUDES)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_COMMON_PATH)/flash_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_COMMON_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/system/media/camera/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/device/mediatek/vendor/camera/kernel-headers
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/vendor/mediatek/proprietary/external/libudf/libladder
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/kernel/imgsensor/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc/camera_feature
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/pd_buf_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/cam
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/camera_3a
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/camera/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera_3a/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/camera_3a/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawb_core_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libflash_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/camera_ae/customae_lib/include
else
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/camera_ae/customae_lib/include
else
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/camera_3a/customae_lib/include
endif
endif
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/custom
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc/custom/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include/mtkcam-interfaces/def
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include/mtkcam-interfaces/utils/metadata/client
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawbsync_v2_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/external/aee/binary/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/perfservice/perfservicenative
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_feature/libvpunr_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libflash_lib/$(PLATFORM)/include
LOCAL_MODULE := libcam_ai3a_headers_v4l2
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

$(info MTKCAM_AAA_PLATFORM=$(MTKCAM_AAA_PLATFORM))

MTKCAM_3A_PATH        := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/
RELATIVE_PATH_MTKCAM_3A_COMMON  := ../

LOCAL_C_INCLUDES += $(MTKCAM_3A_PATH)
LOCAL_C_INCLUDES += $(MTKCAM_3A_PATH)/aaahal/include/public/aaa_hal/
LOCAL_C_INCLUDES += $(MTKCAM_3A_PATH)/aaahal/include/public/
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaahal
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaahal/aaa_hal/
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/include/$(MTKCAM_DRV_PLATFORM)/drv
LOCAL_C_INCLUDES += $(MTKCAM_DRV_INCLUDE)

#-----------------------------------------------------------

LOCAL_SRC_FILES += ai3a_mgr_if.cpp
LOCAL_SRC_FILES += ai3a_mgr.cpp
LOCAL_SRC_FILES += ThreadAI3AImp.cpp

#db path
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL

#for CCU
#LOCAL_SHARED_LIBRARIES += lib3a.ccudrv
#LOCAL_SHARED_LIBRARIES += lib3a.ccuif

#db path
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#

ifeq ($(HAVE_AEE_FEATURE),yes)
    LOCAL_CFLAGS += -DHAVE_AEE_FEATURE
endif

#ISP 5.0
$(info "MTKCAM_IS_ISP_30_PLATFORM=$(MTKCAM_IS_ISP_30_PLATFORM)")
$(info "MTKCAM_IS_ISP_40_PLATFORM=$(MTKCAM_IS_ISP_40_PLATFORM)")
$(info "MTKCAM_IS_ISP_50_PLATFORM=$(MTKCAM_IS_ISP_50_PLATFORM)")
$(info "MTKCAM_IS_IP_BASE=$(MTKCAM_IS_IP_BASE)")
LOCAL_CFLAGS += -DCAM3_3A_ISP_30_EN=$(MTKCAM_IS_ISP_30_PLATFORM)
LOCAL_CFLAGS += -DCAM3_3A_ISP_40_EN=$(MTKCAM_IS_ISP_40_PLATFORM)
LOCAL_CFLAGS += -DCAM3_3A_ISP_50_EN=$(MTKCAM_IS_ISP_50_PLATFORM)

LOCAL_CFLAGS += -DCAM3_3A_IP_BASE=$(MTKCAM_IS_IP_BASE)

LOCAL_CFLAGS += -DUSE_AE_THD=1
LOCAL_CFLAGS += -DCAM3_3ATESTLVL=1

LOCAL_CFLAGS += -DCAM3_3AUT=0
LOCAL_CFLAGS += -DCAM3_3ASTTUT=1
LOCAL_CFLAGS += -DCAM3_3AIT=2
LOCAL_CFLAGS += -DCAM3_3AON=3

LOCAL_CFLAGS += -DCAM3_AF_FEATURE_EN=1
LOCAL_CFLAGS += -DCAM3_LSC_FEATURE_EN=1
LOCAL_CFLAGS += -DCAM3_FLASH_FEATURE_EN=1
LOCAL_CFLAGS += -DCAM3_HIGH_BRIGHTNESS_FLOW_EN=1
LOCAL_CFLAGS += -DCAM3_FLICKER_FEATURE_EN=1
LOCAL_CFLAGS += -DCAM3_LSC2_USE_GAIN=0
LOCAL_CFLAGS += -DCAM3_AE_INTERRUPT_EN=1
LOCAL_CFLAGS += -DCAM3_AAO_NEON_EN=1
LOCAL_CFLAGS += -DCAM3_PSO_NEON_EN=1

ifeq ($(TARGET_BUILD_VARIANT), user)
    LOCAL_CFLAGS += -DAE_PERFRAME_EN=1
else ifeq ($(TARGET_BUILD_VARIANT), userdebug)
    LOCAL_CFLAGS += -DAE_PERFRAME_EN=1
else
    LOCAL_CFLAGS += -DAE_PERFRAME_EN=0
endif

ifeq ($(strip $(MTK_NATIVE_3D_SUPPORT)),yes)
    LOCAL_CFLAGS += -DMTK_NATIVE_3D_SUPPORT
endif


#-----------------------------------------------------------
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils

LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
#LOCAL_SHARED_LIBRARIES += libladder
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
#LOCAL_HEADER_LIBRARIES += libcam_nvram_headers

#LOCAL_HEADER_LIBRARIES += $(MTKCAM_INCLUDE_HEADER_LIB)
#LOCAL_HEADER_LIBRARIES += libmtkcam3_headers

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_SHARED_LIBRARIES += libimgsys_main
else
LOCAL_SHARED_LIBRARIES += libcam.iopipe
endif
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl

LOCAL_SHARED_LIBRARIES += lib3a.awb.core
#LOCAL_SHARED_LIBRARIES += libion
#LOCAL_SHARED_LIBRARIES += libion_mtk
LOCAL_SHARED_LIBRARIES += libaiawb_sun
#LOCAL_SHARED_LIBRARIES_arm64 += libneuron_runaisa
LOCAL_SHARED_LIBRARIES += libaiawb_moon
#LOCAL_SHARED_LIBRARIES_arm64 += libneuron_runaiga
LOCAL_SHARED_LIBRARIES += libaiawb_p1ggm
LOCAL_SHARED_LIBRARIES += libaaa_feature
LOCAL_SHARED_LIBRARIES += libaiawb_fs
LOCAL_SHARED_LIBRARIES += libaiseg_cache

#LOCAL_SHARED_LIBRARIES += lib3a.custom.ae
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_STATIC_LIBRARIES += lib3a.ccu.headers
LOCAL_SHARED_LIBRARIES += lib3a.ae
LOCAL_SHARED_LIBRARIES += lib3a.stat
#LOCAL_HEADER_LIBRARIES += libhardware_headers libandroid_sensor_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
#LOCAL_HEADER_LIBRARIES += libsystem_headers
LOCAL_HEADER_LIBRARIES += libcam_ai3a_headers_v4l2 libmtkcam_aaa_tils_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_SHARED_LIBRARIES += libfeatureiodrv_mem
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_MODULE := libcam.hal3a.v3.ai3a_v4l2
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#--------------------------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)
#########include $(MTKCAM_STATIC_LIBRARY)

################################################################################
#
################################################################################
#include $(CLEAR_VARS)
#include $(call all-makefiles-under,$(LOCAL_PATH))

