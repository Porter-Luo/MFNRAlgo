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
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
################################################################################
ifneq ($(strip $(MTKCAM_HAVE_BSS_SUPPORT)),0)
ifeq ($(strip $(SUPPORT_YUV_BSS)),0)
LOCAL_CFLAGS += -DSUPPORT_BSS
endif
else ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
ifeq ($(strip $(SUPPORT_YUV_BSS)),0)
LOCAL_CFLAGS += -DSUPPORT_BSS
endif
endif
################################################################################
# SWLTM
################################################################################
NEED_SWLTM := 1

################################################################################
LOCAL_SRC_FILES += CaptureFeature_Common.cpp
LOCAL_SRC_FILES += CaptureFeature_ISPUsage.cpp
LOCAL_SRC_FILES += CaptureFeatureRequest.cpp
LOCAL_SRC_FILES += CaptureFeatureNode.cpp
LOCAL_SRC_FILES += CaptureFeatureInference.cpp
LOCAL_SRC_FILES += CaptureFeaturePipe.cpp
LOCAL_SRC_FILES += CaptureFeaturePlugin.cpp
LOCAL_SRC_FILES += ICaptureFeaturePipe.cpp
LOCAL_SRC_FILES += nodes/CustomNode.cpp
LOCAL_SRC_FILES += nodes/RootNode.cpp
LOCAL_SRC_FILES += nodes/RAWNode.cpp

LOCAL_SRC_FILES += nodes/FDNode.cpp
LOCAL_SRC_FILES += nodes/FusionNode.cpp
LOCAL_SRC_FILES += nodes/MultiFrameNode.cpp
LOCAL_SRC_FILES += nodes/DepthNode.cpp
LOCAL_SRC_FILES += nodes/BokehNode.cpp
LOCAL_SRC_FILES += nodes/YUVNode.cpp
LOCAL_SRC_FILES += nodes/MDPNode.cpp
LOCAL_SRC_FILES += exif/ExifWriter.cpp
LOCAL_SRC_FILES += buffer/CaptureBufferPool.cpp
LOCAL_SRC_FILES += thread/CaptureTaskQueue.cpp

LOCAL_CFLAGS += -DCAPTURE_PIPE_IPVER=70

ifeq ($(MTKCAM_OPT_ISP_VER),76)
LOCAL_SRC_FILES += nodes/isp7sp/P2ANode.cpp
LOCAL_SRC_FILES += nodes/isp7sp/EnqueISPWorker.cpp
LOCAL_SRC_FILES += nodes/isp7sp/FRController.cpp
LOCAL_SRC_FILES += nodes/isp7sp/AiSegHelper.cpp
ifeq ($(NEED_SWLTM),1)
LOCAL_SRC_FILES += nodes/isp7sp/swltm/1.0/SwLtmWrapper.cpp
else
LOCAL_SRC_FILES += nodes/isp7sp/swltm/default/SwLtmWrapper.cpp
endif
else ifeq ($(MTKCAM_OPT_ISP_VER),75)
LOCAL_SRC_FILES += nodes/isp7s/P2ANode.cpp
LOCAL_SRC_FILES += nodes/isp7s/EnqueISPWorker.cpp
LOCAL_SRC_FILES += nodes/isp7s/FRController.cpp
LOCAL_SRC_FILES += nodes/isp7s/AIColorHelper.cpp
else
LOCAL_SRC_FILES += nodes/isp7/P2ANode.cpp
LOCAL_SRC_FILES += nodes/isp7/EnqueISPWorker.cpp
LOCAL_SRC_FILES += nodes/isp7/FRController.cpp
endif

################################################################################
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

################################################################################
# DBAccessor
################################################################################
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
################################################################################
# CShot
################################################################################
CSHOT_DESIRE_TIME := 0

ifeq ($(PLATFORM), $(filter $(PLATFORM), mt6983))
CSHOT_DESIRE_TIME := 29
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM), mt6895))
CSHOT_DESIRE_TIME := 29
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM), mt6985))
CSHOT_DESIRE_TIME := 29
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM), mt6897))
CSHOT_DESIRE_TIME := 29
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM), mt6989))
CSHOT_DESIRE_TIME := 29
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM), mt6878))
CSHOT_DESIRE_TIME := 29
endif

LOCAL_CFLAGS += -DCSHOT_DESIRE_TIME=$(CSHOT_DESIRE_TIME)
################################################################################
# CPU Perf
################################################################################
NEED_CPU_PERF := 0

ifeq ($(PLATFORM), $(filter $(PLATFORM), mt6983 mt6989))
NEED_CPU_PERF := 1
endif

LOCAL_CFLAGS += -DNEED_CPU_PERF=$(NEED_CPU_PERF)
################################################################################
# MFLL
################################################################################
MTK_CAPTURE_ISP_VERSION         := 0

ifeq ($(MTKCAM_OPT_CAPTURE_ISP_VERSION),6)
MTK_CAPTURE_ISP_VERSION         := 6
endif

ifeq ($(MTKCAM_OPT_RAW_FORMAT_UTILITY),yes)
    P2_RAW_FORMAT_UTILITY       := 1
else
    P2_RAW_FORMAT_UTILITY       := 0
endif
LOCAL_CFLAGS += -DMTK_CAPTURE_ISP_VERSION=$(MTK_CAPTURE_ISP_VERSION)
LOCAL_CFLAGS += -DP2_RAW_FORMAT_UTILITY=$(P2_RAW_FORMAT_UTILITY)
################################################################################
# MFLL
################################################################################
MFLL_MF_TAG_VERSION           := 0

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6757))
MFLL_MF_TAG_VERSION           := 5
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6763))
MFLL_MF_TAG_VERSION           := 7
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6758))
MFLL_MF_TAG_VERSION           := 8
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6771 mt6775))
MFLL_MF_TAG_VERSION           := 9
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6765))
MFLL_MF_TAG_VERSION           := 10
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),11)
MFLL_MF_TAG_VERSION           := 11
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6768))
MFLL_MF_TAG_VERSION           := 12
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6785))
MFLL_MF_TAG_VERSION           := 13
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),14)
MFLL_MF_TAG_VERSION           := 14
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),15)
MFLL_MF_TAG_VERSION           := 15
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),16)
MFLL_MF_TAG_VERSION           := 16
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),17)
MFLL_MF_TAG_VERSION           := 17
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),18)
MFLL_MF_TAG_VERSION           := 18
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),21)
MFLL_MF_TAG_VERSION           := 21
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),22)
MFLL_MF_TAG_VERSION           := 22
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),23)
MFLL_MF_TAG_VERSION           := 23
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),24)
MFLL_MF_TAG_VERSION           := 24
endif

ifeq ($(MTKCAM_OPT_MFLL_MF_TAG_VERSION),25)
MFLL_MF_TAG_VERSION           := 25
endif

LOCAL_CFLAGS += -DMFLL_MF_TAG_VERSION=$(MFLL_MF_TAG_VERSION)
################################################################################
# MFLL
################################################################################
MFLL_APPLY_RAW_BSS           := 0

ifeq ($(MTKCAM_OPT_MFLL_APPLY_RAW_BSS),yes)
MFLL_APPLY_RAW_BSS           := 1
else ifeq ($(MTKCAM_OPT_CAP_MFLL_APPLY_RAW_BSS),yes)
MFLL_APPLY_RAW_BSS           := 1
endif

LOCAL_CFLAGS += -DMFLL_APPLY_RAW_BSS=$(MFLL_APPLY_RAW_BSS)
################################################################################
# SWNR
################################################################################
SUPPORT_SWNR := 1
ifeq ($(MTKCAM_OPT_SWNR),no)
SUPPORT_SWNR := 0
endif
LOCAL_CFLAGS += -DSUPPORT_SWNR=$(SUPPORT_SWNR)
################################################################################
# AINR
################################################################################
ifeq ($(MTKCAM_OPT_AINR),yes)
LOCAL_CFLAGS+=-DSUPPORT_AINR=1
endif
################################################################################
# PQ Size
################################################################################
SUPPORT_PQ_SIZE := 1
ifeq ($(MTKCAM_OPT_PQ_SIZE),2)
SUPPORT_PQ_SIZE := 2
endif
LOCAL_CFLAGS += -DSUPPORT_PQ_SIZE=$(SUPPORT_PQ_SIZE)
################################################################################
LOCAL_C_INCLUDES += $(call include-path-for, camera)
################################################################################
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core/
################################################################################
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/gralloc_extra/include
LOCAL_C_INCLUDES += $(TOP)/frameworks/native/libs/arect/include
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/libcamera_feature/libdngop_lib/include
################################################################################
LOCAL_C_INCLUDES += $(MTKCAM_ALGO_INCLUDE)/libcore
LOCAL_C_INCLUDES += $(MTKCAM_ALGO_INCLUDE)/libutility

################################################################################
LOCAL_C_INCLUDES += $(MTK_PATH_COMMON)/hal/inc
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal_v4l2/inc
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal_v4l2/inc/isp_tuning
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal_v4l2/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal_v4l2/inc/aaa
else
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
endif
LOCAL_C_INCLUDES += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/custom

## algorithm - mfnr
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libmfnr_lib/$(PLATFORM)/include

LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL

## algorithm - fd
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft

#for libaf_core_lib
LOCAL_SHARED_LIBRARIES += lib3a.af.core

#for libflash_lib
LOCAL_SHARED_LIBRARIES += lib3a.flash

#face_relight
LOCAL_SHARED_LIBRARIES += libfacerelight
################################################################################
ifeq ($(MTKCAM_OPT_CAP_DSDN20),yes)
LOCAL_CFLAGS+=-DSUPPORT_DSDN_20=1
endif

ifeq ($(MTKCAM_OPT_DCE_HFG),yes)
LOCAL_CFLAGS+=-DSUPPORT_DCE=1
LOCAL_CFLAGS+=-DSUPPORT_HFG=1
endif

ifeq ($(MTKCAM_OPT_MDPQOS),yes)
LOCAL_CFLAGS+=-DSUPPORT_MDPQoS=1
endif

ifeq ($(TARGET_BUILD_VARIANT),user)
LOCAL_CFLAGS += -DMTKCAM_TARGET_BUILD_VARIANT="'u'"
endif
ifeq ($(TARGET_BUILD_VARIANT),userdebug)
LOCAL_CFLAGS += -DMTKCAM_TARGET_BUILD_VARIANT="'d'"
endif
ifeq ($(TARGET_BUILD_VARIANT),eng)
LOCAL_CFLAGS += -DMTKCAM_TARGET_BUILD_VARIANT="'e'"
endif

# enable exception
LOCAL_CPPFLAGS := -fexceptions
################################################################################
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
LOCAL_SHARED_LIBRARIES += libimgsys_main

LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libcam.feature_utils

LOCAL_SHARED_LIBRARIES += libcamalgo.dngop
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += lib3a.stat

# HW Util (FD Container)
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_faceResultHandler

# Face Detection
LOCAL_SHARED_LIBRARIES += libfeature.face

# MFNR
ifneq ($(strip $(MTKCAM_HAVE_BSS_SUPPORT)),0)
ifeq ($(strip $(SUPPORT_YUV_BSS)),0)
LOCAL_SHARED_LIBRARIES += lib_bsscore
LOCAL_SHARED_LIBRARIES += libcamalgo.bss
LOCAL_SHARED_LIBRARIES += libcamalgo.BSSwrapper
endif
else ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += libmfllcore
ifeq ($(strip $(SUPPORT_YUV_BSS)),0)
LOCAL_SHARED_LIBRARIES += lib_bsscore
LOCAL_SHARED_LIBRARIES += libcamalgo.mfnr
LOCAL_SHARED_LIBRARIES += libcamalgo.BSSwrapper
endif
endif

LOCAL_SHARED_LIBRARIES += libmtkcam_exif
# Util
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_HEADER_LIBRARIES := libmtkcam_core_headers libutils_headers liblog_headers libisphal_headers

# Plugin
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty.core
# Tuning
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
endif
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.dng
LOCAL_SHARED_LIBRARIES += libcam.hal3a
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.tuning_utils_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers

# 3A, ISP
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers liblscmgr_headers

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

# DualCam
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider

#for libawb_core_lib
LOCAL_SHARED_LIBRARIES += lib3a.awb.core

# MSNR
LOCAL_SHARED_LIBRARIES += liblpnr

# AIColor
LOCAL_SHARED_LIBRARIES += libmtkcam_aicolor

# sub feature
LOCAL_HEADER_LIBRARIES += libcam.feature_utils_headers

# sw ltm lib
ifeq ($(NEED_SWLTM),1)
LOCAL_SHARED_LIBRARIES += libmtkltm
endif

# sw Tsfs lib
ifeq ($(MTKCAM_OPT_ISP_VER),76)
LOCAL_SHARED_LIBRARIES += libcamalgo.tsfs
endif
LOCAL_SHARED_LIBRARIES += libmtkcam_simager
LOCAL_SHARED_LIBRARIES += libcam.halsensor
################################################################################
LOCAL_STATIC_LIBRARIES += libmtkcam.featurepipe.core
################################################################################
#LOCAL_CFLAGS += -DGTEST
################################################################################
LOCAL_MODULE := libmtkcam.featurepipe.capture
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := first
include $(MTKCAM_SHARED_LIBRARY)
################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
