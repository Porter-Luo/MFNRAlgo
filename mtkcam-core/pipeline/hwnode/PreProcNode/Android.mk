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
ifeq ($(MTKCAM_OPT_REDUCE_GRALLOC_VA), yes)
LOCAL_CFLAGS += -DSUPPORT_OPT_NONEED_GRALLOC_VA
endif
################################################################################

#-----------------------------------------------------------
ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_CFLAGS += -DUSING_MTK_LDVT
    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
endif

#-----------------------------------------------------------

LOCAL_CFLAGS += -DMTKCAM_JPEG_ASYNC_WAIT_ENCODE_REQ

#-----------------------------------------------------------
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6983 mt6879 mt6895))
SUPPORT_XTRAW := 1
else
SUPPORT_XTRAW := 0
endif
LOCAL_CFLAGS += -DSUPPORT_XTRAW=$(SUPPORT_XTRAW)
#-----------------------------------------------------------
#-----------------------------------------------------------
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6897 mt6989 mt6878))
SUPPORT_R2Y_3RD := 1
else
SUPPORT_R2Y_3RD := 0
endif
LOCAL_CFLAGS += -DSUPPORT_R2Y_3RD=$(SUPPORT_R2Y_3RD)
#-----------------------------------------------------------

LOCAL_SRC_FILES += adapter/PreProc.cpp
LOCAL_SRC_FILES += PreProcNodeImp.cpp
LOCAL_SRC_FILES += adapter/P1Offline/P1Offline.cpp
LOCAL_SRC_FILES += adapter/ExtendRaw/ExtendRaw.cpp

LOCAL_HEADER_LIBRARIES += $(MTKCAM_INCLUDE_HEADER_LIB)
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers #TODO: remove me
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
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
# Faces

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
#
ifeq ($(HAVE_AEE_FEATURE),yes)
LOCAL_CFLAGS += -DHWNODE_HAVE_AEE_FEATURE=1
else
LOCAL_CFLAGS += -DHWNODE_HAVE_AEE_FEATURE=0
endif

LOCAL_CFLAGS += -DMTKCAM_OPT_ISP_VER=$(MTKCAM_OPT_ISP_VER)

#-----------------------------------------------------------
#

ifeq ($(MTK_CAM_AITRACKING_SUPPORT),yes)
LOCAL_HEADER_LIBRARIES += AITrackingAF_MGR_headers
LOCAL_SHARED_LIBRARIES += libAIOTcore
LOCAL_SHARED_LIBRARIES += libAIODcore
LOCAL_SHARED_LIBRARIES += libAITrackingAFMgr
LOCAL_SHARED_LIBRARIES += libfeature.vsdof.ot_info_provider
endif

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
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
LOCAL_SHARED_LIBRARIES += libmtkcam_camsys_sensor_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_dma_map
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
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
ifneq ($(strip $(MTKCAM_HAVE_BSS_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += lib_bsscore
endif
# RAW16
LOCAL_SHARED_LIBRARIES += libcamalgo.dngop
LOCAL_SHARED_LIBRARIES += libcamalgo.lmv
LOCAL_SHARED_LIBRARIES += libcamalgo.gyro
LOCAL_SHARED_LIBRARIES += libcamalgo.eis
# face feature
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libfeature.face
LOCAL_SHARED_LIBRARIES += libfeature.aiseg
# Stereo FD support
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider
LOCAL_SHARED_LIBRARIES += libfeature.vsdof.fd_info_provider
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

LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.p2g
LOCAL_SHARED_LIBRARIES += libmtkcam_hwnode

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
#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_preprocnode
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#TEST  !!!!!!!!!!
#LOCAL_MULTILIB := 64

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)


################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
