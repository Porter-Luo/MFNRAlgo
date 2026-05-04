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
#-----------------------------------------------------------
MTKCAM_USE_LEGACY_SENSOR_HAL := '0'

#-----------------------------------------------------------
LOCAL_SRC_FILES := \
    HalSensor.cpp \
    HalSensorList.cpp \
    imgsensor_drv.cpp \
    sensor-entity.cpp \
    sensor-ctrl.cpp \

#-----------------------------------------------------------

LOCAL_HEADER_LIBRARIES += libgralloc_extra_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += libcustom_hal_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += mtkcamcore.sensor.kernel_headers
LOCAL_HEADER_LIBRARIES += mtkplatform.headers
LOCAL_HEADER_LIBRARIES += mtkcamcore.sensor
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcameracustom.isp.headers
LOCAL_HEADER_LIBRARIES += libhalIspcomon_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

#-----------------------------------------------------------
ifeq ($(TARGET_BUILD_VARIANT), user)
MTKCAM_LOGENABLE_DEFAULT   := 0
else
MTKCAM_LOGENABLE_DEFAULT   := 1
endif

#-----------------------------------------------------------
ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_CFLAGS += -DUSING_MTK_LDVT
endif

ifneq ($(CUSTOM_KERNEL_MAIN2_IMGSENSOR),)
    LOCAL_CFLAGS += -DMTK_MAIN2_IMGSENSOR
endif

ifneq ($(CUSTOM_KERNEL_SUB_IMGSENSOR),)
    LOCAL_CFLAGS += -DMTK_SUB_IMGSENSOR
endif

ifeq ($(strip $(MTK_CAM_MAX_NUMBER_OF_CAMERA)), 4)
    MTKCAM_CFLAGS += -DMTK_SUB2_IMGSENSOR
endif

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DMTKCAM_LOGENABLE_DEFAULT=$(MTKCAM_LOGENABLE_DEFAULT)

#-----------------------------------------------------------
$(info PLATFORM_VERSION = $(PLATFORM_VERSION))
# example filter for target project. e.g. k6989v1_64, k6989v1_64_hwasan
$(info HAL_TARGET_PROJECT = $(HAL_TARGET_PROJECT))
ifeq ($(HAL_TARGET_PROJECT), $(filter $(HAL_TARGET_PROJECT), mgvi_64_tee_armv82 mgvi_64_tee_cts_armv82 mgvi_64_64only_tee_armv82))
$(info IS_K6989V1_64_TEE_CTS_SUPPORT)
# define IS_{HAL_TARGET_PROJECT}_SUPPORT=1
LOCAL_CFLAGS += -DIS_K6989V1_64_TEE_CTS_SUPPORT=1
endif

#-----------------------------------------------------------
LOCAL_WHOLE_STATIC_LIBRARIES += libcam.halsensor.custom
ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
endif
#
LOCAL_STATIC_LIBRARIES :=

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libdl
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libc++
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
    LOCAL_SHARED_LIBRARIES += libcameracustom.imgsensor.core
    LOCAL_SHARED_LIBRARIES += libcameracustom.cfg_setting.core
else
    ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
        LOCAL_SHARED_LIBRARIES += libcameracustom.imgsensor.core
        LOCAL_SHARED_LIBRARIES += libcameracustom.cfg_setting.core
    endif
endif
LOCAL_SHARED_LIBRARIES += libcam.halsensor.hwintegration
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += lib3a.stat

#
#LOCAL_MULTILIB := 64

#-----------------------------------------------------------
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libcam.halsensor
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))

################################################################################
#       mtkcamcore.sensor.kernel_headers
################################################################################
include $(CLEAR_VARS)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/device/mediatek/vendor/camera/


#-----------------------------------------------------------
LOCAL_MODULE := mtkcamcore.sensor.kernel_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#       mtkplatform.headers
################################################################################
include $(CLEAR_VARS)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/

LOCAL_MODULE := mtkplatform.headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#       mtkcamcore.sensor
################################################################################
include $(CLEAR_VARS)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/

LOCAL_MODULE := mtkcamcore.sensor
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)
