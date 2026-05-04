# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2018. All rights reserved.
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
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------
LOCAL_SRC_FILES += sensorcontroldecision/MtkSensorControlDecision.cpp
LOCAL_SRC_FILES += mtk_pre_tpi_sat/mtk_streaming_sat.cpp
LOCAL_SRC_FILES += s_async/sample_streaming_async.cpp
LOCAL_SRC_FILES += s_async/sample_streaming_meta.cpp
LOCAL_SRC_FILES += s_disp/sample_streaming_disp.cpp
LOCAL_SRC_FILES += s_eisq/sample_streaming_eisq.cpp
LOCAL_SRC_FILES += s_fb/sample_streaming_fb.cpp
LOCAL_SRC_FILES += s_green/sample_streaming_green.cpp
LOCAL_SRC_FILES += s_semi/sample_streaming_semi.cpp
LOCAL_SRC_FILES += s_hdr10p/sample_streaming_app_disp.cpp
LOCAL_SRC_FILES += s_hdr10p/sample_streaming_app_rec.cpp
LOCAL_SRC_FILES += s_dual/sample_streaming_dual.cpp
LOCAL_SRC_FILES += s_multi/sample_streaming_multi_recq.cpp
LOCAL_SRC_FILES += s_multi/sample_streaming_multi_disp.cpp
LOCAL_SRC_FILES += s_auto_switch/sample_streaming_auto_switch.cpp
LOCAL_SRC_FILES += s_tpi_ut/s_tpi_ut.cpp
LOCAL_SRC_FILES += s_pre_tpi/sample_streaming_pre_tpi.cpp
LOCAL_SRC_FILES += s_pre_tpi_sat/sample_streaming_sat.cpp
LOCAL_SRC_FILES += preproc/sample_preproc_predata.cpp
LOCAL_SRC_FILES += preproc/sample_preproc_postdata.cpp
LOCAL_SRC_FILES += preproc/sample_preproc_dynamic_apudc.cpp
#-----------------------------------------------------------
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core/featurePipe/core/include
#
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/common/vsdof/vsdof_common.mk
LOCAL_C_INCLUDES += $(VSDOF_COMMON_INC)

LOCAL_HEADER_LIBRARIES := mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libcam.zoomoverridemgr

LOCAL_HEADER_LIBRARIES += libmtkcam_hal_custom_utils_headers
LOCAL_SHARED_LIBRARIES += libmtkcam_hal_custom_utils

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DPLATFORM_SDK_VERSION=$(PLATFORM_SDK_VERSION)

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libcam.zoomoverridemgr

ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += libmfllcore
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_exif
LOCAL_SHARED_LIBRARIES += libcam.halsensor
endif

ifneq ($(strip $(MTKCAM_HAVE_AINR_SUPPORT)),0)
    MTKCAM_HAVE_AICAPTURE_SUPPORT := 1
else ifneq ($(strip $(MTKCAM_HAVE_AIHDR_SUPPORT)),0)
    MTKCAM_HAVE_AICAPTURE_SUPPORT := 1
else ifneq ($(strip $(MTKCAM_HAVE_AISHUTTER2_SUPPORT)), 0)
    MTKCAM_HAVE_AICAPTURE_SUPPORT := 1
else
    MTKCAM_HAVE_AICAPTURE_SUPPORT := 0
endif
ifneq ($(strip $(MTKCAM_HAVE_AICAPTURE_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += libaicapturecore
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libfacerelight
endif
ifneq ($(strip $(MTKCAM_HAVE_AISHUTTER2_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += libcamalgo.ais2
LOCAL_SHARED_LIBRARIES += libmgr3a.adapt
endif

LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libcamalgo.dngop
LOCAL_SHARED_LIBRARIES += libcamalgo.sat
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_simager
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty.core
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider

# ULog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
# tuning dump
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
# HDR
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_SHARED_LIBRARIES += libimgsys_main
else
LOCAL_SHARED_LIBRARIES += libcam.iopipe
endif
# SWNR
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
endif
LOCAL_SHARED_LIBRARIES += libcameracustom
# FD
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils

LOCAL_SHARED_LIBRARIES += libmtkcam_simager
# Dump Buffer
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider
#
ifeq ($(MTKCAM_OPT_LPCNR),yes)
LOCAL_SHARED_LIBRARIES += liblpcnr
endif
#-----------------------------------------------------------
ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.mfnr
endif
ifneq ($(strip $(MTKCAM_HAVE_BSS_SUPPORT)),0)
LOCAL_SHARED_LIBRARIES += lib_bsscore
endif
#CamCoordinator
LOCAL_SHARED_LIBRARIES += libmtkcam_camcoordinator
LOCAL_SHARED_LIBRARIES += libmtkcam_camsys_sensor_utils
LOCAL_SHARED_LIBRARIES += libcam.sensor_mode_helper
#4 Cell
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.remosaic
# HDR
ifneq ($(strip $(MTKCAM_HAVE_HDR_SUPPORT)),0)
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.hdr
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.rawhdr
ifeq ($(MTKCAM_OPT_HDR_HAS_BRACKETING), yes)
LOCAL_SHARED_LIBRARIES += libmtkcam_bracketing
endif
endif
# AINR
ifneq ($(strip $(MTKCAM_HAVE_AINR_SUPPORT)),0)
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.ainr
endif
#AIHDR
ifneq ($(strip $(MTKCAM_HAVE_AIHDR_SUPPORT)),0)
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.aihdr
endif
#AISHUTTER2
ifneq ($(strip $(MTKCAM_HAVE_AISHUTTER2_SUPPORT)),0)
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.aishutter2
endif
# ZSDHDR
ifneq ($(strip $(MTKCAM_HAVE_HDR_SUPPORT)),0)
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.zsdhdr
LOCAL_SHARED_LIBRARIES += libcam.chdr
endif
ifeq ($(MTKCAM_OPT_ISP_VER), 60)
LOCAL_CFLAGS+=-DUPPORT_ISP_VER=60
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.tk_depth_cp
else
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.tk_depth
endif
#
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider
# FB
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.fb
# tk_bokeh
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.tk_bokeh

LOCAL_STATIC_LIBRARIES +=

LOCAL_SHARED_LIBRARIES += libmtkcam.featurepipe.depthmap
LOCAL_SHARED_LIBRARIES += libmtkcam_simager

LOCAL_SHARED_LIBRARIES += libfeature.hdr10
LOCAL_SHARED_LIBRARIES += libpq_sec
LOCAL_SHARED_LIBRARIES += libcamalgo.hdr10p

#-----------------------------------------------------------
ifeq ($(MTK_CAM_FOLDABLE_MULTI_SUPPORT),yes)
MTKCAM_FOLDABLE_MULTI_SUPPORT ?= 1
$(warning "MTKCAM_FOLDABLE_MULTI_SUPPORT == 1")
else
MTKCAM_FOLDABLE_MULTI_SUPPORT ?= 0
$(warning "MTKCAM_FOLDABLE_MULTI_SUPPORT == 0")
endif
LOCAL_CFLAGS += -DMTKCAM_FOLDABLE_MULTI_SUPPORT="$(MTKCAM_FOLDABLE_MULTI_SUPPORT)"
#-----------------------------------------------------------

#CShot
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam.plugin.cshot

LOCAL_HEADER_LIBRARIES += mtk_kernel_headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_HEADER_LIBRARIES += libhardware_headers
LOCAL_HEADER_LIBRARIES += libimgsys_commheader
LOCAL_HEADER_LIBRARIES += libimgsys_cmtheader
LOCAL_HEADER_LIBRARIES += libimgsys_mainheader
LOCAL_HEADER_LIBRARIES += libimgsys_v4l2header
LOCAL_HEADER_LIBRARIES += libimgsys_cmemheader
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libimgsyscmnheader_defaults
LOCAL_HEADER_LIBRARIES += ibmtkcam.tuning_utils_headers
LOCAL_HEADER_LIBRARIES += libapu_dcheader.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_HEADER_LIBRARIES += libcam.feature_utils_headers

LOCAL_SHARED_LIBRARIES += libapudcutils
LOCAL_HEADER_LIBRARIES += libhal3a_headers

ifneq ($(strip $(MTKCAM_HAVE_AICAPTURE_SUPPORT)),0)
LOCAL_HEADER_LIBRARIES += libaicapture.platform_headers
endif
ifneq ($(strip $(MTKCAM_HAVE_BSS_SUPPORT)),0)
LOCAL_HEADER_LIBRARIES += libbsscore_headers
endif

# SAT N3D
LOCAL_HEADER_LIBRARIES += libfeature.vsdof.nvram_provider.headers
LOCAL_HEADER_LIBRARIES += libfeature.vsdof.hal.n3d.headers
LOCAL_SHARED_LIBRARIES += libcamalgo.n3d
LOCAL_SHARED_LIBRARIES += libfeature.vsdof.nvram_provider

# Vrp
LOCAL_SHARED_LIBRARIES += libfeature_vrp
LOCAL_SHARED_LIBRARIES += libmtkcam_streamutils
#-----------------------------------------------------------
LOCAL_MULTILIB := first
LOCAL_MODULE := libmtkcam_thirdparty.mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := first
ifneq ($(strip $(MTKCAM_HAVE_MFB_SUPPORT)),0)
LOCAL_REQUIRED_MODULES += \
    mfnr_rawconditioner_tuning_conf \
    mfnr_lite_tuning_conf \
    mfnr_yuv_post_tuning_conf
endif
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
