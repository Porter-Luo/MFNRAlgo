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
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/common/vsdof/vsdof_common.mk

########## internal header library ##########
include $(CLEAR_VARS)

LOCAL_MODULE := libfeature.vsdof.hal.headers
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/include
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

include $(MTKCAM_BUILD_HEADER_LIBRARY)

############### shared library ##############
include $(CLEAR_VARS)

ISP7S_PLATFORM := mt6886 mt6985
ISP7SP_PLATFORM := mt6897 mt6989 mt6878

ifneq (, $(findstring $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), $(ISP7SP_PLATFORM)))
  STEREO_HAL_ISP_GEN := isp7sp
else
  STEREO_HAL_ISP_GEN := default
endif
$(info "stereo_hal build folder is $(STEREO_HAL_ISP_GEN)")

LOCAL_WHOLE_STATIC_LIBRARIES := \
    libfeature.vsdof.hal.n3d \
	libfeature.vsdof.hal.videoaidepth \
	libfeature.vsdof.hal.gf

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libcutils \
	libmtkcam_ulog \
	libmtkcam.debugwrapper \
	libmtkcam_stdutils \
	libmtkcam_imgbuf_v2 \
	libmtkcam_metadata \
	libmtkcam_metastore \
	libmtkcam_tuning_utils \
	libmtkcam_calibration_provider \
	libmtkcam_jsondata \
	libmtkcam_hwutils \
	libcameracustom \
	libcam.hal3a.ctrl \
	libcam.halsensor \
	libcam.hal3a.v3.nvram.v4l2 \
	libcamalgo.vsf \
	libcamalgo.vaidepth \
	libcamalgo.n3d \
	libfeature.stereo.provider \
	libfeature.vsdof.3a_info_provider \
	libfeature.vsdof.fd_info_provider \
	libfeature.vsdof.ot_info_provider \
	libfeature.vsdof.nvram_provider

LOCAL_CFLAGS := \
    -Werror \
    -ferror-limit=0

#-----------------------------------------------------------
LOCAL_MODULE := libfeature.vsdof.hal
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := first
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
