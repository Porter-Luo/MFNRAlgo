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
# libdng_headers
################################################################################
include $(CLEAR_VARS)

-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

#-----------------------------------------------------------
#For BuildInTypes.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/system/media/camera/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
#For AEPlineTable.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/custom
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc/custom/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera_3a/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ALGO_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawb_core_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libflash_lib/$(PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libaf_core_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libcommon_lib/lib3a.stat/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include

# isp tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/isp_tuning/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation/isp_tuning/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation/isp_tuning/$(INTERPOLATION_FOLDER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation

LOCAL_MODULE := libdng_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)



ifneq ($(PLATFORM_VERSION),4.4.4)
################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
LOCAL_SRC_FILES += dngInfoImp.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

ifneq (,$(filter $(strip $(ISPHAL_MAJOR_VER)), v2 v3))
    $(info "dng ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) skip Werror")
else
    $(info "dng ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) use Werror")
    LOCAL_CFLAGS += -Werror
    LOCAL_CFLAGS += -ferror-limit=0
endif

ISPHAL_PLATFORM  = ISP_HAL_$(call to-upper,$(MTKCAM_TARGET_BOARD_PLATFORM))

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)

# Sandbox IPC
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers
LOCAL_HEADER_LIBRARIES += libcam_ipc_nvbuf_headers
LOCAL_HEADER_LIBRARIES += libcam_ipc_tdp_headers

#
#-----------------------------------------------------------
#
LOCAL_HEADER_LIBRARIES += libdng_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers liblscmgr_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.lsctbl.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lscMgrApi
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_HEADER_LIBRARIES += libmtkcam_aaa_tils_headers mtkcam_interfaces_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers

#ULOG
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libfeatureiodrv_mem

# Sandbox IPC
LOCAL_SHARED_LIBRARIES += libcam_ipc_nvbuf_client
# temp disable ipc for tuning data provider
# LOCAL_SHARED_LIBRARIES += libcam_ipc_tdp_client

# property
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils

LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
#-----------------------------------------------------------
#
LOCAL_MODULE := libcam.hal3a.v3.dng
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)
#include $(MTKCAM_STATIC_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#include $(call all-makefiles-under,$(LOCAL_PATH))

endif
