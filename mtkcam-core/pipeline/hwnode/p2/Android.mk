# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2017. All rights reserved.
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
# -----------------------------------------------------------------------------
# Header Library
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam.hwnode_headers.p2

LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/../..

include $(MTKCAM_BUILD_HEADER_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/driver.mk

################################################################################
ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
LOCAL_CFLAGS += -DSUPPORT_MFNR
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
LOCAL_SRC_FILES += P2_CaptureProcessor.cpp
LOCAL_SRC_FILES += P2_Cropper.cpp
LOCAL_SRC_FILES += P2_DumpPlugin.cpp
LOCAL_SRC_FILES += P2_Info.cpp
LOCAL_SRC_FILES += P2_Logger.cpp
LOCAL_SRC_FILES += P2_MDPProcessor.cpp
LOCAL_SRC_FILES += P2_MWData.cpp
LOCAL_SRC_FILES += P2_MWFrame.cpp
LOCAL_SRC_FILES += P2_MWFrameRequest.cpp
LOCAL_SRC_FILES += P2_StreamingNode.cpp
LOCAL_SRC_FILES += P2_Param.cpp
LOCAL_SRC_FILES += P2_Request.cpp
LOCAL_SRC_FILES += P2_ScanlinePlugin.cpp
LOCAL_SRC_FILES += P2_DrawIDPlugin.cpp
LOCAL_SRC_FILES += P2_VRGralloc.cpp
LOCAL_SRC_FILES += P2_SMVRQueue.cpp
LOCAL_SRC_FILES += P2_StreamingProcessor.cpp
LOCAL_SRC_FILES += P2_Streaming_Data.cpp
LOCAL_SRC_FILES += P2_Streaming_EIS.cpp
LOCAL_SRC_FILES += P2_Streaming_FSC.cpp
LOCAL_SRC_FILES += P2_Streaming_SMVR.cpp
LOCAL_SRC_FILES += P2_Streaming_VSDOF.cpp
LOCAL_SRC_FILES += P2_Streaming_Zoom.cpp

LOCAL_SRC_FILES += P2_Streaming_Draw.cpp
LOCAL_SRC_FILES += P2_Util.cpp
LOCAL_SRC_FILES += P2_CaptureNode.cpp

LOCAL_HEADER_LIBRARIES += $(MTKCAM_INCLUDE_HEADER_LIB)
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libgralloc_metadata_headers
LOCAL_HEADER_LIBRARIES += libgralloc_extra_headers

#
LOCAL_HEADER_LIBRARIES += libmtkcam_algorithm_headers
#
LOCAL_HEADER_LIBRARIES += libcameracustom_headers

LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
#
LOCAL_HEADER_LIBRARIES += libmtkcam.hwnode_headers
# Faces

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

LOCAL_CFLAGS += -DMTKCAM_OPT_ISP_VER=$(MTKCAM_OPT_ISP_VER)

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
#
LOCAL_SHARED_LIBRARIES += libmtkcam_hwnode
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
LOCAL_SHARED_LIBRARIES += libmtkcam_prerelease
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
LOCAL_SHARED_LIBRARIES += libcamalgo.lmv
LOCAL_SHARED_LIBRARIES += libcamalgo.eis
LOCAL_SHARED_LIBRARIES += libcamalgo.sat
#
LOCAL_SHARED_LIBRARIES += libimgsys_main
LOCAL_SHARED_LIBRARIES += libfeature_fsc
ifeq ($(MTK_CAM_EIS_SUPPORT), yes)
LOCAL_SHARED_LIBRARIES += libfeature_eis
LOCAL_SHARED_LIBRARIES += libcameracustom.eis
endif
LOCAL_SHARED_LIBRARIES += libmtkcam_simager
# mfnr core
ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += libmfllcore
endif
ifneq ($(strip $(MTKCAM_HAVE_BSS_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += lib_bsscore
endif
# Stereo FD support
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider
LOCAL_SHARED_LIBRARIES += libcamalgo.fsc
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils

ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
endif

LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.streaming
LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.capture

LOCAL_SHARED_LIBRARIES += lib3a.stat

LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL

#tuning utils
MTKCAM_HW_NODE_USING_TUNING_UTILS := 1
# MTKCAM_HW_NODE_USING_TUNING_UTILS = disable:0 / enable:1
ifeq ($(MTKCAM_HW_NODE_USING_TUNING_UTILS), 1)
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
endif
LOCAL_CFLAGS += -DMTKCAM_HW_NODE_USING_TUNING_UTILS=$(MTKCAM_HW_NODE_USING_TUNING_UTILS)

#-----------------------------------------------------------
# MPEG4 writer
LOCAL_SHARED_LIBRARIES += libmediandk
#-----------------------------------------------------------
LOCAL_MULTILIB := first
#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_hwnode.p2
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
