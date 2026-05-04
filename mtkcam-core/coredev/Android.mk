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
# -----------------------------------------------------------------------------
# Header Library
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam.cordev_headers

LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/..

include $(MTKCAM_BUILD_HEADER_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

#-----------------------------------------------------------
LOCAL_SRC_FILES += CoreDeviceBase.cpp
LOCAL_SRC_FILES += PipelineModelImpl_ISP.cpp
LOCAL_SRC_FILES += FeatureSettingPolicy_ISP.cpp
LOCAL_SRC_FILES += ISPStreamBuffers.cpp
LOCAL_SRC_FILES += CoreDeviceStreamImpl.cpp
LOCAL_SRC_FILES += CoreDeviceCapImpl.cpp
LOCAL_SRC_FILES += CoreDeviceFDImpl.cpp
LOCAL_SRC_FILES += CoreDeviceWPEImpl.cpp
LOCAL_SRC_FILES += PipelineModelImpl_Streaming.cpp
LOCAL_SRC_FILES += CoreDeviceEISImpl.cpp
LOCAL_SRC_FILES += CoreDeviceBSSImpl.cpp
LOCAL_SRC_FILES += custom/FeatureSettingPolicy_ISP_Capture_Custom.cpp

ifeq ($(strip $(MTK_NN_AI_CAM_SUPPORT)), yes)
ifeq ($(strip $(MTK_NN_SDK_SUPPORT)), yes)
LOCAL_CFLAGS += -DMTKCAM_AIMEMC_SUPPORT
# AI
LOCAL_SRC_FILES += ai/memc/CoreDeviceAiMemcImpl.cpp
LOCAL_SRC_FILES += ai/memc/AiMemcLibrary.cpp
endif
endif



#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam.cordev_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers      # ITuningDataProvider
LOCAL_HEADER_LIBRARIES += libisphalplugin_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libcameracustom.isp.headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_custom_headers

# HDR10+ helper
LOCAL_SHARED_LIBRARIES += libfeature.hdr10
LOCAL_SHARED_LIBRARIES += libpq_sec
LOCAL_SHARED_LIBRARIES += libcamalgo.hdr10p
#

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include

#
LOCAL_CFLAGS += -DLOG_TAG='"mtkcam-coredev"'
#

#-----------------------------------------------------------
LOCAL_WHOLE_STATIC_LIBRARIES +=
#
LOCAL_STATIC_LIBRARIES +=

#-----------------------------------------------------------
ifeq ($(MTK_CAM_EIS_SUPPORT), yes)
LOCAL_SHARED_LIBRARIES += libcameracustom.eis
endif

LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
#
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty.core
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libmtkcam_packutils
LOCAL_SHARED_LIBRARIES += libmtkcam_metaconv
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_grallocutils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_feature_utils
#
LOCAL_SHARED_LIBRARIES += libmtkcam_preprocnode
LOCAL_SHARED_LIBRARIES += libmtkcam_streamutils
LOCAL_SHARED_LIBRARIES += libmtkcam_pipeline
LOCAL_SHARED_LIBRARIES += libmtkcam_hwnode
LOCAL_SHARED_LIBRARIES += libmtkcam_hwnode.jpegnode
LOCAL_SHARED_LIBRARIES += libmtkcam_hwnode.p2
LOCAL_SHARED_LIBRARIES += libmtkcam_detectnode
LOCAL_SHARED_LIBRARIES += libfeature_vrp
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libfeature.face
LOCAL_SHARED_LIBRARIES += libmtkcam_faceResultHandler
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_pipeline_fbm
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcamalgo.eis
LOCAL_SHARED_LIBRARIES += libcamalgo.gyro
LOCAL_SHARED_LIBRARIES += libcamalgo.fsc
LOCAL_SHARED_LIBRARIES += libcamalgo.lmv
LOCAL_SHARED_LIBRARIES += libcamalgo.sat
LOCAL_SHARED_LIBRARIES += libcamalgo.WarpMapResizer
LOCAL_SHARED_LIBRARIES += libmtkcam_simager
LOCAL_SHARED_LIBRARIES += libmtkcam_exif
LOCAL_SHARED_LIBRARIES += libfeaturepolicy_dbhandler
LOCAL_SHARED_LIBRARIES += libfeature_eis

LOCAL_SHARED_LIBRARIES += libimgsys_main
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp

#android
LOCAL_SHARED_LIBRARIES += libmtkcam_hal_core_featurepolicy
LOCAL_SHARED_LIBRARIES += libmtkcam_hal_core_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_pipelinepolicy

# BSS
LOCAL_SHARED_LIBRARIES += lib_bsscore

# AI
ifeq ($(strip $(MTK_NN_AI_CAM_SUPPORT)), yes)
ifeq ($(strip $(MTK_NN_SDK_SUPPORT)), yes)
LOCAL_SHARED_LIBRARIES += libneuron_runtime.7
endif
endif

# Custom feature
LOCAL_SHARED_LIBRARIES += libmtkcam_custom_feature

# AIColor
LOCAL_SHARED_LIBRARIES += libmtkcam_aicolor
#-----------------------------------------------------------
LOCAL_MULTILIB := first
LOCAL_MODULE := libmtkcam_coredev
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)


################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
