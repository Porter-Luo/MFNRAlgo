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

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/imgstream/imgstream.mk

#-----------------------------------------------------------
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/CtrlMetaBufMgr.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/FrameCbDataMgr.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/FrameSyncTokenMgr.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/IImgStream.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/ImgStream.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/ImgStreamMgr.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/ImgsysDaemonComm.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/ObjectPool.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/RegisteredFdMgr.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/RequestInfoMgr.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/SubdevEventObserver.cpp
LOCAL_SRC_FILES += $(IMGSTREAM_SW_VERSION_MAIN)/VNDescBufMgr.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(IMGSTREAM_CFLAGS)
LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers

LOCAL_HEADER_LIBRARIES += libimgstream-drv-headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_HEADER_LIBRARIES += libimgstream_guard_headers
LOCAL_HEADER_LIBRARIES += libimgsys_cmtheader
LOCAL_HEADER_LIBRARIES += libimgsys_v4l2header
LOCAL_HEADER_LIBRARIES += libimgsys_mainheader
LOCAL_HEADER_LIBRARIES += libimgsys_sensorheader

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES := libutils libcutils libmtkcam_stdutils libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libc++
LOCAL_SHARED_LIBRARIES += libimgsys_cmt
LOCAL_SHARED_LIBRARIES += libimgsys_v4l2
LOCAL_SHARED_LIBRARIES += libimgsys_sensor
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam_fdsan
LOCAL_SHARED_LIBRARIES += libapudcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_diputils
LOCAL_SHARED_LIBRARIES += libimgstream-custom
LOCAL_SHARED_LIBRARIES += libimgstream-drv
LOCAL_SHARED_LIBRARIES += libimgstream-guard
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl

#-----------------------------------------------------------
#LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libimgsys_main
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(call all-makefiles-under, $(LOCAL_PATH))
