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
#
################################################################################
include $(CLEAR_VARS)
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/common/faceeffect/facefeature.mk

#-----------------------------------------------------------
LOCAL_SRC_FILES += DetectNodeImp.cpp
LOCAL_SRC_FILES += processor/BaseDetectProcessor.cpp
LOCAL_SRC_FILES += processor/ProcessorSimpleFactory.cpp
LOCAL_SRC_FILES += processor/fd/FDProcessor.cpp
LOCAL_SRC_FILES += coordinate/CoordinateTransform.cpp
ifeq ($(MTK_CAM_AITRACKING_SUPPORT),yes)
LOCAL_SHARED_LIBRARIES += libAIOTcore
LOCAL_SHARED_LIBRARIES += libAIODcore
LOCAL_SHARED_LIBRARIES += libAITrackingAFMgr
LOCAL_SHARED_LIBRARIES += libfeature.vsdof.ot_info_provider
LOCAL_SRC_FILES += processor/TrackingAF/TrackingAFProcessor.cpp
LOCAL_SRC_FILES += processor/TrackingAF/utils/TrackingAFUtil.cpp
LOCAL_CFLAGS += -DSUPPORT_TRACKING=1
endif
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += AITrackingAF_MGR_headers
#mtkcam
#utility

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#
ifeq ($(MTKCAM_OPT_FD_PERIOD),33)
LOCAL_CFLAGS += -DMTKCAM_FD_PERIOD=33
else
LOCAL_CFLAGS += -DMTKCAM_FD_PERIOD=66
endif

ifeq ($(PLATFORM), $(filter $(PLATFORM),mt6739 mt6761))
LOCAL_CFLAGS += -DMTKCAM_DISABLE_FACE_PRIORITY=1
else
LOCAL_CFLAGS += -DMTKCAM_DISABLE_FACE_PRIORITY=0
endif

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libcutils
#
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_streamutils
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += liblog libutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libcam.hal3a
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcamalgo.fsc
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
LOCAL_SHARED_LIBRARIES += libfeature.vsdof.fd_info_provider
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
# face feature
LOCAL_SHARED_LIBRARIES += libfeature.face
LOCAL_SHARED_LIBRARIES += libfeature.aiseg
# Stereo FD support
LOCAL_SHARED_LIBRARIES += libfeature.stereo.provider
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
# Hwnode
LOCAL_SHARED_LIBRARIES += libmtkcam_hwnode
# LOCAL_WHOLE_STATIC_LIBRARIES +=
# #
# LOCAL_STATIC_LIBRARIES +=

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_detectnode
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
LOCAL_MULTILIB := first

#-----------------------------------------------------------
#[EP_TEMP]#]include $(MTKCAM_STATIC_LIBRARY)
include $(MTKCAM_SHARED_LIBRARY)


################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
