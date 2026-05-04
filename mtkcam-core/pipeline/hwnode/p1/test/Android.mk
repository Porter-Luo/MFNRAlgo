# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2015. All rights reserved.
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

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/../include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal_v4l2/inc
else
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
endif
LOCAL_MODULE := mtkcam-ut-p1node-headers
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/driver.mk

################################################################################
ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6761))
LOCAL_CFLAGS += -DSUPPORT_MFNR
endif
endif
################################################################################
ifeq ($(MTK_CAM_EIS_SUPPORT), yes)
LOCAL_CFLAGS += -DSUPPORT_EIS
endif
################################################################################

#-----------------------------------------------------------
ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_CFLAGS += -DUSING_MTK_LDVT
    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
endif

#-----------------------------------------------------------

LOCAL_CFLAGS += -DMTKCAM_JPEG_ASYNC_WAIT_ENCODE_REQ

################################################################################
LOCAL_SRC_FILES += main.cpp
LOCAL_SRC_FILES += P1NodeUT.cpp
################################################################################

LOCAL_HEADER_LIBRARIES += mtkcam-ut-p1node-headers
LOCAL_HEADER_LIBRARIES += $(MTKCAM_INCLUDE_HEADER_LIB)
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
#
#
LOCAL_HEADER_LIBRARIES += libmtkcam_algorithm_headers
#
LOCAL_HEADER_LIBRARIES += libcameracustom_headers

LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
#
LOCAL_HEADER_LIBRARIES += libmtkcam.hwnode_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.standalone_isp_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal_core_utils_headers
# Faces

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#
ifeq ($(HAVE_AEE_FEATURE),yes)
LOCAL_CFLAGS += -DHWNODE_HAVE_AEE_FEATURE=1
else
LOCAL_CFLAGS += -DHWNODE_HAVE_AEE_FEATURE=0
endif

LOCAL_CFLAGS += -DMTKCAM_OPT_ISP_VER=$(MTKCAM_OPT_ISP_VER)

#-----------------------------------------------------------
#
LOCAL_SHARED_LIBRARIES += libmtkcam_detectnode

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libdl
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libhardware
#
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_grallocutils
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_streamutils
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_packutils
LOCAL_SHARED_LIBRARIES += libmtkcam_prerelease
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libmtkcam_camcoordinator
LOCAL_SHARED_LIBRARIES += libmtkcam_dma_map
LOCAL_SHARED_LIBRARIES += libmtkcam.logicalcaminfoprovider
LOCAL_SHARED_LIBRARIES += libmtkcam_camsys_sensor_utils
#
LOCAL_SHARED_LIBRARIES += libmtkcam_hal_core_featurepolicy
#
LOCAL_SHARED_LIBRARIES += libmtkcam_camctrl
LOCAL_SHARED_LIBRARIES += libmtkcam_camcontroller
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_SHARED_LIBRARIES += libimgsys_main
else
LOCAL_SHARED_LIBRARIES += libcam.iopipe
endif
LOCAL_SHARED_LIBRARIES += libfeature_fsc
ifeq ($(MTK_CAM_EIS_SUPPORT), yes)
LOCAL_SHARED_LIBRARIES += libfeature_eis
LOCAL_SHARED_LIBRARIES += libcameracustom.eis
endif
# AEE
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
# JpegNode
LOCAL_SHARED_LIBRARIES += libmtkcam_simager
LOCAL_SHARED_LIBRARIES += libmtkcam_exif
#LOCAL_SHARED_LIBRARIES += libstereoinfoaccessor_vsdof
# sensor
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
ifeq ($(MTK_CAM_VHDR_SUPPORT), yes)
# vhdr
LOCAL_SHARED_LIBRARIES += libcam.vhdr
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_VHDR_SUPPORT=1
else
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_VHDR_SUPPORT=0
endif
# mfnr core
ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += libmfllcore
endif
# RAW16
LOCAL_SHARED_LIBRARIES += libcamalgo.dngop
LOCAL_SHARED_LIBRARIES += libcamalgo.lmv
LOCAL_SHARED_LIBRARIES += libcamalgo.gyro
LOCAL_SHARED_LIBRARIES += libcamalgo.eis
# face feature
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libfeature.face
# LOCAL_SHARED_LIBRARIES += libcamalgo.ispfeaturem
# Stereo FD support
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider
LOCAL_SHARED_LIBRARIES += libcamalgo.fsc
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils

ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
endif

LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.streaming
LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.capture

LOCAL_SHARED_LIBRARIES += libmtkcam_synchelper
LOCAL_SHARED_LIBRARIES += lib3a.flash

LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += lib3a.awb.core
LOCAL_SHARED_LIBRARIES += lib3a.af.core
# for AE, thirdparty preview quality check
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty.core

LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.dng
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL

LOCAL_SHARED_LIBRARIES += libmtkcam_pipeline
LOCAL_SHARED_LIBRARIES += libmtkcam_hwnode
LOCAL_SHARED_LIBRARIES += libmtkcam_p1node
#　LOCAL_SHARED_LIBRARIES += libmtkcam_pipelinemodel_isp
LOCAL_SHARED_LIBRARIES += libmtkcam_hal_core_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils_poweronoffcontroller

LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.p2g

#legacy support
MTKCAM_HW_NODE_WITH_LEGACY_SUPPORT := 0
ifeq ($(MTKCAM_DRV_ISP_VERSION), 30)
MTKCAM_HW_NODE_WITH_LEGACY_SUPPORT = 1
endif
#$(info MTKCAM_DRV_ISP_VERSION = $(MTKCAM_DRV_ISP_VERSION) ;)
#$(info MTKCAM_HW_NODE_WITH_LEGACY_SUPPORT = $(MTKCAM_HW_NODE_WITH_LEGACY_SUPPORT) ;)
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_WITH_LEGACY_SUPPORT=$(MTKCAM_HW_NODE_WITH_LEGACY_SUPPORT)

#tuning utils
MTKCAM_HW_NODE_USING_TUNING_UTILS := 1
# MTKCAM_HW_NODE_USING_TUNING_UTILS = disable:0 / enable:1
ifeq ($(MTKCAM_HW_NODE_USING_TUNING_UTILS), 1)
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
endif
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_USING_TUNING_UTILS=$(MTKCAM_HW_NODE_USING_TUNING_UTILS)

MTKCAM_HW_NODE_LCS_SUPPORT := 1
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_LCS_SUPPORT=$(MTKCAM_HW_NODE_LCS_SUPPORT)

#using 3A set list
MTKCAM_HW_NODE_USING_3A_LIST := 0
# MTKCAM_HW_NODE_USING_3A_LIST = disable:0 / enable:1
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_USING_3A_LIST=$(MTKCAM_HW_NODE_USING_3A_LIST)

#-----------------------------------------------------------
# mtkcam hw node Log Level (for compile-time loglevel control)
ifndef MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT
ifeq ($(TARGET_BUILD_VARIANT),user)
    MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT   := 2
else ifeq ($(TARGET_BUILD_VARIANT),userdebug)
    MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT   := 3
else
    MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT   := 4
endif
endif
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_LOG_LEVEL_DEFAULT=$(MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT)
#-----------------------------------------------------------
# MPEG4 writer
LOCAL_SHARED_LIBRARIES += libmediandk
#-----------------------------------------------------------
LOCAL_MULTILIB := first
# ExternalIsp
LOCAL_SHARED_LIBRARIES += libmtkcam_externalisploader

################################################################################
LOCAL_MODULE := mtkcam-ut-p1node
LOCAL_MODULE_TAGS := optional
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := 64
include $(MTKCAM_BUILD_NATIVE_TEST)
