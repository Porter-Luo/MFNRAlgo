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

LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/effectHal.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/common/vsdof/vsdof_common.mk
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DTARGET_BUILD_VARIANT

ifneq ($(MTKCAM_IP_BASE),0)

## pipe
LOCAL_SRC_FILES += \
    DepthMapPipe.cpp \
    IDepthMapPipe.cpp \
    DepthMapPipeUsage.cpp \
    DepthMapRequest.cpp \
    DepthMapPipeNode.cpp \
    DepthMapPipeType.cpp \
    DepthMapPipeUtils.cpp \
    DepthMapPipeTimer.cpp

## power saving manager
LOCAL_SRC_FILES += \
    powerSaving/PSMgr.cpp

## buffer size manager
LOCAL_SRC_FILES += \
    bufferSizeMgr/BaseBufferSizeMgr.cpp \
    bufferSizeMgr/NodeBufferSizeMgr.cpp

## image size manager
LOCAL_SRC_FILES += \
    imageSizeMgr/NodeImageSizeMgr.cpp

## sensor data manager
LOCAL_SRC_FILES += \
    sensorData/SensorDataMgr.cpp \
    sensorData/SensorDataWrapper.cpp

## buffer pool manager
LOCAL_SRC_FILES += \
    bufferPoolMgr/NodeBufferHandler.cpp \
    bufferPoolMgr/NodeBufferPoolMgr.cpp \
    bufferPoolMgr/LoopBufferMgr.cpp

## buffer config
LOCAL_SRC_FILES += \
    bufferConfig/BaseBufferConfig.cpp

## policy
LOCAL_SRC_FILES += \
    policy/BufferCountPolicy.cpp

## flow option
LOCAL_SRC_FILES += \
    flowOption/imgparams/ImgParamTemplateProvider.cpp \
    flowOption/DepthMapFlowOption.cpp

## nodes
LOCAL_SRC_FILES += \
    nodes/RootNode.cpp \
    nodes/FEFMNode.cpp \
    nodes/N3DNode.cpp \
    nodes/DVSNode.cpp \
    nodes/DVPNode.cpp \
    nodes/GFNode.cpp \
    nodes/GFAFNode.cpp \
    nodes/WPENode.cpp \
    nodes/DLDepthNode.cpp \
    nodes/SlantNode.cpp \
    nodes/MENode.cpp

## utils
LOCAL_SRC_FILES += \
    utils/CountingSemaphore.cpp \
    utils/Log.cpp

endif

LOCAL_HEADER_LIBRARIES += $(MTKCAM_INCLUDE_HEADER_LIB)
LOCAL_HEADER_LIBRARIES += \
    libmtkcam_core_headers \
    libcameracustom_headers \
    libmtkcam_featurepipe_core_headers \
    libdepthmappipe_headers \
    libmtkcam_dpe_headers_sp \
    libcam_halisp_utils_headers \
    libcam_db_ext_headers \
    libcam_db_module_headers

LOCAL_WHOLE_STATIC_LIBRARIES += \
    libmtkcam.featurepipe.core

LOCAL_SHARED_LIBRARIES += \
    liblog \
    libutils \
    libcutils \
    libmtkcam_ulog \
    libmtkcam_stdutils \
    libmtkcam_hwutils \
    libmtkcam_metadata \
    libmtkcam_metastore \
    libmtkcam_tuning_utils \
    libmtkcam_modulehelper \
    libmtkcam.debugwrapper \
    libmtkcam_simager \
    libmtkcam_exif \
    libmtkcam_imgbuf_v2 \
    libmtkcam_perfctrl \
    libcam.feature_utils \
    libcam.utils.sensorprovider \
    libmtkcam.featurepipe.p2g \
    libfeature.face \
    libfeature.vsdof.hal \
    libfeature.vsdof.3a_info_provider \
    libcamalgo.vsdofUtil \
    libfeature.stereo.provider \
    libcameracustom \
    libcamalgo.fdft \
    libcamalgo.rotate \
    libimgsys_main \
    libmtkcam_dpe_sp \
    libeffecthal.base \
    libcam.halisp.v4l2 \
    libcam.hal3a.v3.nvram.v4l2 \
    libcam.halisp.utils \
    libcam.halsensor

# LOCAL_CFLAGS += -DGTEST
# LOCAL_CFLAGS += -DGTEST_PROFILE
# LOCAL_CFLAGS += -DGTEST_PARTIAL
LOCAL_CFLAGS += -DUNDER_DEVELOPMENT
################################################################################
LOCAL_MULTILIB := first
LOCAL_MODULE := libmtkcam.featurepipe.depthmap
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_SHARED_LIBRARY)

include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
