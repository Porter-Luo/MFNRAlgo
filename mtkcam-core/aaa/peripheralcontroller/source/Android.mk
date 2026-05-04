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
#       libcam.peripheralcontroller
################################################################################
include $(CLEAR_VARS)

#--------------------source code file-----------------------
LOCAL_SRC_FILES += PeripheralController.cpp
#-----------------------------------------------------------

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0

#--------------------shared library-------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lensdrv
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ozoomdrv
LOCAL_SHARED_LIBRARIES += libcam.hal3a.oisdrv
LOCAL_SHARED_LIBRARIES += libcam.hal3a.tofdrv
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ircutdrv
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.strobe
LOCAL_SHARED_LIBRARIES += libfeatureiodrv_mem libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += lib3a.cculog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
# android library
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils

#--------------------header library-------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.ozoomdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.oisdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.ircutdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libsensor_core
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

#-----------------------------------------------------------
LOCAL_MODULE := libcam.peripheralcontroller
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#       libmtkcam_peripheralcontroller_headers
################################################################################
include $(CLEAR_VARS)

#--------------------define path-------------------------------------------------
MTKCAM_HAL3A_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_PERIPHERACONTROLLER_HEADER_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/peripheralcontroller

#--------------------include path---------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/utils/hw
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_ROOT_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_HAL3A_ROOT_PATH)/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PERIPHERACONTROLLER_HEADER_PATH)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PERIPHERACONTROLLER_HEADER_PATH)/source
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_feature/libgyro_lib/libcamalgo.gyro/$(MTKCAM_TARGET_BOARD_PLATFORM)/include

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_peripheralcontroller_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)
#-----------------------------------------------------------

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))

