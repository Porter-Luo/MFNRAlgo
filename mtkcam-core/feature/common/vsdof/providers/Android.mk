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

LOCAL_MODULE := libfeature.stereo.provider.headers
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

include $(MTKCAM_BUILD_HEADER_LIBRARY)

############### static library ##############
include $(CLEAR_VARS)

LOCAL_WHOLE_STATIC_LIBRARIES := \
	libfeature.vsdof.hal.fefm_setting_provider \
    libfeature.vsdof.hal.setting_provider \
    libfeature.vsdof.hal.size_provider \
	libfeature.vsdof.hal.tuning_provider

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libcutils \
	libutils \
	libmtkcam_ulog \
	libmtkcam_debugutils \
	libmtkcam.debugwrapper \
	libmtkcam.logicalcaminfoprovider \
	libmtkcam_jsonconvertor \
	libmtkcam_jsondata \
    libmtkcam_modulehelper \
	libmtkcam_stdutils \
	libmtkcam_imgbuf_v2 \
	libmtkcam_metadata \
	libmtkcam_camsys_sensor_utils \
	libmtkcam_hal3a_provider \
	libcameracustom \
	libcamalgo.vsdofUtil \
	libcamalgo.vaidepth \
	libcam.peripheralcontroller \
	libcam.halsensor \
	libfeature.stereo.platform \
	libfeature.vsdof.3a_info_provider \
	libfeature.vsdof.fd_info_provider \
	libfeature.vsdof.ot_info_provider \
	libfeature.vsdof.nvram_provider \
	libfeatureiodrv_mem

LOCAL_CFLAGS := \
    -Werror \
    -ferror-limit=0

#-----------------------------------------------------------
LOCAL_MODULE := libfeature.stereo.provider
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
