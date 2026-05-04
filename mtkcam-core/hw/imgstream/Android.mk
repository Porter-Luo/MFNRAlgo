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
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/imgstream/imgstream.mk

################################################################################
#
################################################################################
include $(CLEAR_VARS)
LOCAL_MODULE := libimgstream_common_headers
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc/drv/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/inc
#
LOCAL_HEADER_LIBRARIES += device_kernel_headers
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += device_kernel_headers
#
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
LOCAL_MODULE := libimgstream_guard_headers
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc/utils/guard
#
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
LOCAL_MODULE := libimgstream-drv-headers
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc/drv/common
#
LOCAL_HEADER_LIBRARIES += mtk_kernel_headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += mtk_kernel_headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
#
LOCAL_HEADER_LIBRARIES += libapu_dcheader.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += libapu_dcheader.$(MTKCAM_TARGET_BOARD_PLATFORM)
#
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
LOCAL_MODULE := libimgsys_mainheader
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc/main
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/inc/main/hw
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
LOCAL_MODULE := libimgsys_v4l2header
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc/utils/v4l2
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
LOCAL_MODULE := libimgsys_sensorheader
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc/utils/sensor
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
LOCAL_MODULE := libimgsys_cmtheader
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/inc/utils/sys
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/inc
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(call all-makefiles-under, $(LOCAL_PATH))
