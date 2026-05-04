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
# libcam_ipc_tdp_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk


LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/ipc/TuningDataProvider/inc

LOCAL_MODULE := libcam_ipc_tdp_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# libcam_ipc_server_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk


LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_C_INCLUDES)



#------------------- ISP Include -----------------------------------

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/nvram
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/0
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/0/isphal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/v2/0
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)

#------------------- Interpolation Include ------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/isp_tuning/

#------------------- Custom Include ------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa

#------------------- Algo Include ------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libcommon_lib/lib3a.stat/v2_0/include

#------------------- Feature Include ----------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_feature/libfdft_lib/libcamalgo.fdft/include

#------------------- DB Include ----------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_ext/crossbuild/include

#------------------- NvBuf IPC ----------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += inc

LOCAL_MODULE := libcam_ipc_server_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# libcam_ipc_client_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk


LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_C_INCLUDES)



#------------------- ISP Include -----------------------------------

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/nvram
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/0
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/0/isphal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)

#------------------- Custom Include ------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa

#------------------- Algo Include ----------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libgma_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/liblce_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libdce_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawb_v2_lib/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libcommon_lib/lib3a.stat/v2_0/include

#------------------- Feature Include ----------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_feature/libfdft_lib/libcamalgo.fdft/include

#------------------- NvBuf IPC ----------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += inc

LOCAL_MODULE := libcam_ipc_client_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# libcam_ipc_tdp_server
################################################################################
include $(CLEAR_VARS)


LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt8195)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt8195)
LOCAL_CFLAGS += -DMTKCAM_ISP7_IT
endif

MTKCAM_HAL3A_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_HAL3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
MTKCAM_HAL3A_HEADER_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
MTKCAM_IPC_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/ipc


LOCAL_SRC_FILES += src/TuningDataProviderIPCServer.cpp
LOCAL_SRC_FILES += src/TuningDataProviderParam.cpp


#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#LOCAL_CFLAGS += -DSHM_TEST
LOCAL_CFLAGS += -DMTK_IPC_SERVER_TEST


LOCAL_HEADER_LIBRARIES += libcutils_headers libcam_ipc_server_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers libcam.isp.custom.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_ipc_tdp_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

# IPC Common
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers

# IPC NvBuf
LOCAL_HEADER_LIBRARIES += libcam_ipc_nvbuf_headers

# IPC MTK Wrapper
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers

# IPC Facility
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_core_internal_headers mtkcam_interfaces_headers


LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils

LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider

LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper

# property
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper


# IPC Facility
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_core
LOCAL_SHARED_LIBRARIES += libmtkcam_ca


# IPC
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_common_server
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_mtk_server

#-----------------------------------------------------------
LOCAL_MODULE := libcam_ipc_tdp_server
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
LOCAL_PRELINK_MODULE := false
LOCAL_MULTILIB := 64
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
#-----------------------------------------------------------

include $(MTKCAM_SHARED_LIBRARY)



################################################################################
# libcam_ipc_tdp_client
################################################################################
include $(CLEAR_VARS)

MTKCAM_HAL3A_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_HAL3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
MTKCAM_HAL3A_HEADER_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
MTKCAM_IPC_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/ipc


LOCAL_SRC_FILES += src/TuningDataProviderIPCClient.cpp
LOCAL_SRC_FILES += src/TuningDataProviderParam.cpp


#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#LOCAL_CFLAGS += -DSHM_TEST
LOCAL_CFLAGS += -DMTK_IPC_SERVER_TEST
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt8195)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt8195)
LOCAL_CFLAGS += -DMTKCAM_ISP7_IT
endif

LOCAL_HEADER_LIBRARIES += libcutils_headers libcam_ipc_client_headers
#LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers libcam.isp.custom.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_ipc_tdp_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

# IPC Common
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers

# IPC NvBuf
LOCAL_HEADER_LIBRARIES += libcam_ipc_nvbuf_headers

# IPC MTK Wrapper
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers

# IPC Facility
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_core_internal_headers mtkcam_interfaces_headers


LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libutils

# property
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper


# IPC
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_mtk_client
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_common_client

# IPC Facility
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_core
LOCAL_SHARED_LIBRARIES += libmtkcam_ca

#-----------------------------------------------------------
LOCAL_MODULE := libcam_ipc_tdp_client
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
LOCAL_PRELINK_MODULE := false
LOCAL_MULTILIB := 64
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
#-----------------------------------------------------------

include $(MTKCAM_SHARED_LIBRARY)



include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
