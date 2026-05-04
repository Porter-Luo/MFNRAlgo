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

#
# libispfeature
#
LOCAL_PATH:= $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/include
# v4l2 -----------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/mtk/isphal/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include/fw_me
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/fw_me
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/fw_ra
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/fw_obc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/ispblocks

LOCAL_EXPORT_C_INCLUDE_DIRS += \
    $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc \
    $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/$(MTK_CAM_SW_VERSION) \
    $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa \
    $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa \
    $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning \
    $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning/$(MTK_CAM_SW_VERSION) \
    $(MTK_PATH_COMMON)/kernel/imgsensor/inc \
    $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/lib/libutility/utilSystem \
    $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawb_core_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include \

LOCAL_EXPORT_C_INCLUDE_DIRS += \
    $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libflash_lib/$(PLATFORM)/include \
    $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/lib/libutility/utilSystem \
    $(MTK_PATH_COMMON)/hal/inc/custom/aaa  \
    $(MTK_PATH_SOURCE)/custom

#3a
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libaf_core_lib/$(MTKCAM_TARGET_BOARD_PLATFORM)/include

# fw_aics
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libaics_lib/libcamalgo.aics/$(PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libaics_lib/libcamalgo.vaics/$(PLATFORM)/include

# isp tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/isp_tuning/

ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_PLATFORM)/external/ldvt/include
endif

-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/modulecfg_$(MTKCAM_TARGET_BOARD_PLATFORM).mk
LOCAL_CFLAGS += -DEN_DM_LIGHTWEIGHT=$(EN_DM_LIGHTWEIGHT)

LOCAL_MODULE := libinterpolation_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

#-----------------------------------------------------------

include $(CLEAR_VARS)
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

LOCAL_MODULE_TAGS := optional

LOCAL_PRELINK_MODULE:=false

LOCAL_ARM_MODE := arm
CFLAGS+= -fno-strict-aliasing -Os

LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)

# LOCAL_CFLAGS += -Werror
# LOCAL_CFLAGS += -ferror-limit=0

# module enable
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/modulecfg_$(MTKCAM_TARGET_BOARD_PLATFORM).mk
LOCAL_CFLAGS += -DEN_RNR_R1=$(EN_RNR_R1)
LOCAL_CFLAGS += -DEN_RNR_R2=$(EN_RNR_R2)
LOCAL_CFLAGS += -DEN_RNR_R3=$(EN_RNR_R3)
LOCAL_CFLAGS += -DEN_RNR_T1=$(EN_RNR_T1)
LOCAL_CFLAGS += -DEN_CSMCS_D1=$(EN_CSMCS_D1)
LOCAL_CFLAGS += -DEN_QRM_R1=$(EN_QRM_R1)
LOCAL_CFLAGS += -DEN_QRM_T1=$(EN_QRM_T1)
LOCAL_CFLAGS += -DEN_AKS_D1=$(EN_AKS_D1)
LOCAL_CFLAGS += -DEN_TDSHP_P1A=$(EN_TDSHP_P1A)
LOCAL_CFLAGS += -DEN_TDSHP_P1B=$(EN_TDSHP_P1B)
LOCAL_CFLAGS += -DEN_MM_E1=$(EN_MM_E1)
LOCAL_CFLAGS += -DEN_FWMM=$(EN_FWMM)

# median filter enable
LOCAL_CFLAGS += -DEN_MEDIAN_FILTER_INPUT=$(EN_MEDIAN_FILTER_INPUT)
LOCAL_CFLAGS += -DEN_DM_LIGHTWEIGHT=$(EN_DM_LIGHTWEIGHT)

LOCAL_INTPL_SRC_FILES:= \
    $(patsubst %.cpp, isp_tuning/modules/%.cpp, $(notdir $(wildcard $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/isp_tuning/modules/*.cpp)))

LOCAL_SRC_FILES:= \
    isp_feature.cpp \
    fw_tnr/isp_tnc2tcy.cpp \
    fw_tnr/isp_tnrfw.cpp \
    fw_tnr/isp_tnrfw_mfnr.cpp \
    fw_me/isp7_fw_me_dll.cpp \
    fw_ra/fw_ra.cpp \
    fw_rnr/fw_rnr.cpp \
    fw_obc/fw_obc.cpp \
    fw_aicolor/fw_aicolor.cpp \
    fw_csee/fw_csee.cpp \
    fw_cssnr/fw_cssnr.cpp \
    fw_gyromv_integrator/fw_gyromv_integrator.cpp \
    ccm_interpolation.cpp \
    facenr_interpolation.cpp \
    isp_tuning/isp_interpolation.cpp \
    fw_tripod_detection/fw_tripod_detect.cpp \
    $(LOCAL_INTPL_SRC_FILES) \
    isp_tuning/isp_tripod_smooth_dm.cpp \
    isp_tuning/isp_tripod_smooth_ee.cpp \
    isp_tuning/isp_tripod_smooth_me.cpp \
    isp_tuning/isp_tripod_smooth_snr.cpp \
    isp_tuning/isp_tripod_smooth_tnr.cpp \


PLATFORM := $(call to-lower,$(MTKCAM_PLATFORM))

LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils

LOCAL_SHARED_LIBRARIES := \
    libcutils \
    liblog

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_SHARED_LIBRARIES += libcamalgo.utility
LOCAL_HEADER_LIBRARIES += libcameracustom_headers

#For fw_aics
ifeq ($(EN_CSMCS_D1),1)
    LOCAL_SRC_FILES += fw_aics/fw_aics.cpp
    LOCAL_SHARED_LIBRARIES += libcamalgo.aics libcamalgo.vaics
endif

#debug aaa param
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers

#For AE
LOCAL_SHARED_LIBRARIES += lib3a.stat
#LOCAL_HEADER_LIBRARIES += libhardware_headers libutils_headers
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils libcam.halisp.utils
LOCAL_HEADER_LIBRARIES += libinterpolation_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers

#3a
LOCAL_HEADER_LIBRARIES += libmgr3a_adapt_headers libcam_ae_v4l2_headers libmtkcam_hal3a_headers

LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_CFLAGS += -DUSING_MTK_LDVT
    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
endif

LOCAL_MODULE:= libispfeature_mtkcam.v4l2
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#LOCAL_MULTILIB := 32

include $(MTKCAM_SHARED_LIBRARY)
include $(call all-makefiles-under,$(LOCAL_PATH))
