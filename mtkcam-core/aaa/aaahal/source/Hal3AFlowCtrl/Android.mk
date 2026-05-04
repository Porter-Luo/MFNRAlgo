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
#       libcam.hal3a.ctrl
################################################################################
include $(CLEAR_VARS)

#--------------------include define-------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
#--------------------------------------------------------------------------------

#--------------------flags----------------------------------
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif

ifeq ($(BUILD_MTK_LDVT),yes)
LOCAL_CFLAGS += -DUSING_MTK_LDVT
endif

#ifeq ($(HAVE_AEE_FEATURE),yes)
#LOCAL_CFLAGS += -DHAVE_AEE_FEATURE
#LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
#endif

LOCAL_CFLAGS += -DCAM3_3ATESTLVL=1

LOCAL_CFLAGS += -DCAM3_3AUT=0
LOCAL_CFLAGS += -DCAM3_3ASTTUT=1
LOCAL_CFLAGS += -DCAM3_3AIT=2
LOCAL_CFLAGS += -DCAM3_3AON=3

# Sandbox IPC
LOCAL_CFLAGS += -DMTK_3A_IPC

ifeq ($(TARGET_BUILD_VARIANT), eng)
    LOCAL_CFLAGS += -DMTK_SUPPORT_TIMEOUT=15000
else
    LOCAL_CFLAGS += -DMTK_SUPPORT_TIMEOUT=15000
endif

# [3AHAL Customize plug-in]
LOCAL_CFLAGS += -DHAL3A_CUSTOM_FLOW=1

$(info "libcam.hal3a.ctrl - MTKCAM_AAA_HAL_PLATFORM=$(MTKCAM_AAA_HAL_PLATFORM)")

ifeq ($(MTKCAM_AAA_HAL_PLATFORM), ISP7S)
    #LOCAL_CFLAGS += -Werror
    LOCAL_CFLAGS += -ferror-limit=0
    LOCAL_CFLAGS += -Wno-unused-parameter
endif

#-----------------------------------------------------------

#--------------------source code file-----------------------
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_thread/ThreadBase.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_thread/Thread3A.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/metadata_helper/MetadataHelper.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/Hal3AFlowCtrlImp.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/Hal3AFrameInfoMgr.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/EventObserver.cpp
LOCAL_SRC_FILES += platform/$(MTKCAM_AAA_HAL_PLATFORM)/Hal3ADump.cpp
LOCAL_SRC_FILES += platform/$(MTKCAM_AAA_HAL_PLATFORM)/Hal3AFlowCtrlMetaBuff.cpp
# for Stereo Feature
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/sync3a_control/Sync3AFlowCtrl.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/sync3a_control/Sync3ADataCtrl.cpp

#-----------------------------------------------------------

#--------------------shared library-------------------------
LOCAL_SHARED_LIBRARIES += libutilscallstack
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libcam.hal3a
LOCAL_SHARED_LIBRARIES += libcam.hal3a.guard
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
#LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.dng
LOCAL_SHARED_LIBRARIES += libprocessgroup
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
# android library
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
# CTM
LOCAL_SHARED_LIBRARIES += libmtkcam_taskmgr

# algo libarary
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libfeature.aiseg

LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.dng
LOCAL_SHARED_LIBRARIES += libcam.hal3a.policy
LOCAL_SHARED_LIBRARIES += libcam.peripheralcontroller
LOCAL_SHARED_LIBRARIES += libcam.hal3a.3aProvider

# Sandbox IPC
LOCAL_SHARED_LIBRARIES += libcam_ipc_hal3a_client
#
LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.p2g
LOCAL_SHARED_LIBRARIES += libcam.3a_isp.utils
# fd transfer
LOCAL_SHARED_LIBRARIES += libmtkcam_fdWarpConvert

# [3AHAL Customize plug-in]
LOCAL_SHARED_LIBRARIES += libcam.hal3a.custom

# C2PS
LOCAL_SHARED_LIBRARIES += libmtkcam_c2psperfctrl

#-----------------------------------------------------------

#--------------------header library-------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcam_3a_isp_headers

# Sandbox IPC
LOCAL_HEADER_LIBRARIES += libcam_ipc_hal3a_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers

# [3AHAL Customize plug-in]
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_custom_headers
#-----------------------------------------------------------

#-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.ctrl
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# LOCAL_MODULE := libmtkcam_hal3a_provider
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk

# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/Hal3AProvider.cpp

# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif

#LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libcam.hal3a
# #-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_hal3a_provider
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# LOCAL_MODULE := libcam.hal3a.policy
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk

# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_policy/Hal3APolicy.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_policy/FlashPolicy.cpp
# LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_policy/AeAfPolicy.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_policy/AePolicy.cpp
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_policy/Ai3aPolicy.cpp
# [3AHAL Customize plug-in] move to libcam.hal3a.custom
#LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_policy/CustomPolicy.cpp

# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif

$(info "libcam.hal3a.policy - MTKCAM_AAA_HAL_PLATFORM=$(MTKCAM_AAA_HAL_PLATFORM)")

ifeq ($(MTKCAM_AAA_HAL_PLATFORM), ISP71)
LOCAL_CFLAGS += -DPLATFORM_ISP71
else ifeq ($(MTKCAM_AAA_HAL_PLATFORM), ISP7S)
LOCAL_CFLAGS += -DPLATFORM_ISP7S
endif

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.hal3a.3aProvider
# android library
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.policy
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# LOCAL_MODULE := libcam.hal3a.guard
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk

# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/aaa_hal_guard/Hal3AGuard.cpp

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0

#for user_load judgment
ifeq ($(TARGET_BUILD_VARIANT), user)
LOCAL_CFLAGS += -DIS_BUILD_USER=1
else
LOCAL_CFLAGS += -DIS_BUILD_USER=0
endif
# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_android_headers

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
# android library
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.guard
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# LOCAL_MODULE := libcam.hal3a.3aProvider
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk

# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += $(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)/HalBlackBoard.cpp

# LOCAL_CFLAGS += -Werror
# LOCAL_CFLAGS += -ferror-limit=0

# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += mtkcam_halif_headers

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif

$(info "libcam.hal3a.3aProvider - MTKCAM_AAA_HAL_PLATFORM=$(MTKCAM_AAA_HAL_PLATFORM)")

ifeq ($(MTKCAM_AAA_HAL_PLATFORM), ISP71)
LOCAL_CFLAGS += -DPLATFORM_ISP71
else ifeq ($(MTKCAM_AAA_HAL_PLATFORM), ISP7S)
LOCAL_CFLAGS += -DPLATFORM_ISP7S
endif

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
# android library
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.3aProvider
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#       libmtkcam_hal3a_headers
################################################################################
include $(CLEAR_VARS)

#--------------------include define-------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
#-----------------------------------------------------------

#--------------------define path-------------------------------------------------
MTKCAM_HAL3A_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_HAL3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
MTKCAM_HAL3A_HEADER_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
MTKCAM_HAL3A_FLOW_CTRL_SOURCE_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl

$(info "========================AAA_HAL_CTRL.MK=============================")
$(info "TOP=$(TOP)")
$(info "MTK_PATH_SOURCE=$(MTK_PATH_SOURCE)")
$(info "VERSION=$(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)")
$(info "MTKCAM_HAL3A_HEADER_PATH=$(MTKCAM_HAL3A_HEADER_PATH)")
$(info "MTKCAM_HAL3A_FLOW_CTRL_SOURCE_PATH=$(MTKCAM_HAL3A_FLOW_CTRL_SOURCE_PATH)")
$(info "========================AAA_HAL_CTRL.MK=============================")
#-----------------------------------------------------------

#--------------------include path---------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_ROOT_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_COMMON_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_COMMON_PATH)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_HEADER_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_HEADER_PATH)/public
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_FLOW_CTRL_SOURCE_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_FLOW_CTRL_SOURCE_PATH)/$(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
#
LOCAL_HEADER_LIBRARIES += libcam_stt_v4l2_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libcam_stt_v4l2_headers libcam_metabuffer_headers
#-----------------------------------------------------------
# TODO - change the header path
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/drv/include/$(MTKCAM_TARGET_BOARD_PLATFORM)/drv
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)
#-----------------------------------------------------------

LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers libcutils_headers libutils_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_android_headers

LOCAL_MODULE := libmtkcam_hal3a_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)
#-----------------------------------------------------------

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))

