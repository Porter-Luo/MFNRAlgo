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
################################################################################
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/common/vsdof/vsdof_common.mk
$(info building sfp MTKCAM_PLATFORM=$(MTKCAM_PLATFORM) PLATFORM=$(PLATFORM))

ifneq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6739)
LOCAL_CFLAGS += -DSUPPORT_IMG3O
endif

ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6739)
LOCAL_CFLAGS += -DFORCE_ZOOM_BEFORE_TPI=1
else
LOCAL_CFLAGS += -DFORCE_ZOOM_BEFORE_TPI=0
endif

ifeq ($(MTK_CAM_EIS_SUPPORT), yes)
LOCAL_CFLAGS += -DSUPPORT_EIS
endif

LOCAL_CFLAGS += -DSUPPORT_WATCHDOG=0
################################################################################
################################################################################
LOCAL_SRC_FILES += StreamingFeature_Common.cpp
LOCAL_SRC_FILES += StreamingFeatureTimer.cpp
LOCAL_SRC_FILES += StreamingFeatureType.cpp
LOCAL_SRC_FILES += StreamingFeatureData.cpp
LOCAL_SRC_FILES += StreamingFeatureNode.cpp
LOCAL_SRC_FILES += NextIO.cpp
LOCAL_SRC_FILES += NextIO_Demand.cpp
LOCAL_SRC_FILES += NextIO_Request.cpp
LOCAL_SRC_FILES += NextIO_ReqInfo.cpp
LOCAL_SRC_FILES += NextIO_StreamOutMap.cpp
LOCAL_SRC_FILES += NextIO_StreamSet.cpp
LOCAL_SRC_FILES += NextIO_Type.cpp
LOCAL_SRC_FILES += BasicImg.cpp
LOCAL_SRC_FILES += HandleDataInfo.cpp
LOCAL_SRC_FILES += AdvPQCtrl.cpp
LOCAL_SRC_FILES += SyncCtrl.cpp
LOCAL_SRC_FILES += SyncCtrlMediator.cpp
LOCAL_SRC_FILES += ImgBufferStore.cpp
LOCAL_SRC_FILES += RootNode.cpp
LOCAL_SRC_FILES += P2ANode.cpp
LOCAL_SRC_FILES += G_MENode.cpp
LOCAL_SRC_FILES += G_DSNode.cpp
LOCAL_SRC_FILES += G_DIPNode.cpp
LOCAL_SRC_FILES += P2SMNode.cpp
LOCAL_SRC_FILES += WarpNode.cpp
LOCAL_SRC_FILES += EISNode.cpp
LOCAL_SRC_FILES += HelperNode.cpp
LOCAL_SRC_FILES += VendorMDPNode.cpp
LOCAL_SRC_FILES += TPINode.cpp
LOCAL_SRC_FILES += TPI_AsyncNode.cpp
LOCAL_SRC_FILES += TPI_DispNode.cpp
LOCAL_SRC_FILES += TPI_APPNode.cpp
LOCAL_SRC_FILES += NullNode.cpp
LOCAL_SRC_FILES += IStreamingFeaturePipe.cpp
LOCAL_SRC_FILES += StreamingFeaturePipe.cpp
LOCAL_SRC_FILES += Dummy_StreamingFeaturePipe.cpp
LOCAL_SRC_FILES += StreamingFeaturePipeUsage.cpp
LOCAL_SRC_FILES += TPIUsage.cpp
LOCAL_SRC_FILES += DivUsage.cpp
LOCAL_SRC_FILES += P2Group.cpp
LOCAL_SRC_FILES += WarpBase.cpp
LOCAL_SRC_FILES += WarpStream.cpp
LOCAL_SRC_FILES += MDPWrapper.cpp
LOCAL_SRC_FILES += WPEWarpStream.cpp
LOCAL_SRC_FILES += EISQControl.cpp
LOCAL_SRC_FILES += FrameControl.cpp
LOCAL_SRC_FILES += OutputControl.cpp
LOCAL_SRC_FILES += DepthNode.cpp
LOCAL_SRC_FILES += SFP_Topology.cpp
LOCAL_SRC_FILES += BokehNode.cpp
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886 mt6897 mt6989 mt6878))
  LOCAL_CFLAGS += -DSUPPORT_ISP_VER=75
else
  LOCAL_CFLAGS += -DSUPPORT_ISP_VER=70
endif
#LOCAL_SRC_FILES += SMVRHal.cpp
# Bokeh
LOCAL_C_INCLUDES += $(VSDOF_COMMON_INC)
LOCAL_SRC_FILES += ColorizedDepthUtil.cpp

#TPI
LOCAL_SRC_FILES += tpi/TPIMgr.cpp
LOCAL_SRC_FILES += tpi/TPIMgr_PluginWrapper.cpp
LOCAL_SRC_FILES += tpi/TPIMgr_PluginPathBuilder.cpp
LOCAL_SRC_FILES += tpi/TPIMgr_Util.cpp
################################################################################
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
################################################################################
LOCAL_C_INCLUDES += $(call include-path-for, camera)
################################################################################
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core
################################################################################
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/gralloc_extra/include
ifeq ($(strip $(MTKCAM_LEGACY_MDP_SUPPORT)),1)
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/dpframework/include
endif
LOCAL_C_INCLUDES += $(TOP)/frameworks/native/libs/nativewindow/include
LOCAL_C_INCLUDES += $(TOP)/frameworks/native/libs/arect/include
################################################################################
LOCAL_C_INCLUDES += $(MTKCAM_ALGO_INCLUDE)/libcore
LOCAL_C_INCLUDES += $(MTKCAM_ALGO_INCLUDE)/libutility
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/libcamera_ext/lib/libwarp

################################################################################
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/include/common/fb
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/include/common/FaceDetection/FD4.0
################################################################################
LOCAL_C_INCLUDES += $(MTK_PATH_COMMON)/hal/inc
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
LOCAL_C_INCLUDES += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)
################################################################################
LOCAL_HEADER_LIBRARIES += libgralloc_extra_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers      # ITuningDataProvider
LOCAL_HEADER_LIBRARIES += libisphalplugin_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
################################################################################
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libcamalgo.warp
LOCAL_SHARED_LIBRARIES += libcamalgo.fsc
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_SHARED_LIBRARIES += libimgsys_main
else
LOCAL_SHARED_LIBRARIES += libcam.iopipe
endif
LOCAL_SHARED_LIBRARIES += libfeature.face
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty.core
LOCAL_SHARED_LIBRARIES += libcamalgo.lmv
LOCAL_SHARED_LIBRARIES += libcamalgo.gyro
LOCAL_SHARED_LIBRARIES += libcamalgo.eis
LOCAL_SHARED_LIBRARIES += libcamalgo.sat
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libfeature.vsdof.hal
ifeq ($(MTK_CAM_EIS_SUPPORT), yes)
LOCAL_SHARED_LIBRARIES += libfeature_eis
LOCAL_SHARED_LIBRARIES += libcameracustom.eis
endif
LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.depthmap
LOCAL_SHARED_LIBRARIES += libmtkcam_exif
# Dynamic Tuning Use
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
# for dump
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider
LOCAL_SHARED_LIBRARIES += libfeature.vsdof.ot_info_provider
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libcamalgo.WarpMapResizer
LOCAL_SHARED_LIBRARIES += libmtkcam_simager
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libfeature.mcnr
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcamalgo.InlineCompGyro
################################################################################
LOCAL_STATIC_LIBRARIES += libmtkcam.featurepipe.core
LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.p2g
################################################################################
LOCAL_SHARED_LIBRARIES += libfeaturepolicy_dbhandler
################################################################################
# CTM
LOCAL_SHARED_LIBRARIES += libmtkcam_taskmgr
# C2PS
LOCAL_SHARED_LIBRARIES += libmtkcam_c2psperfctrl
################################################################################
LOCAL_MULTILIB := first
LOCAL_MODULE := libmtkcam.featurepipe.streaming
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_SHARED_LIBRARY)
################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
