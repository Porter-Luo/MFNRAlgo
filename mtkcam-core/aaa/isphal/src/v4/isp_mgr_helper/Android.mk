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
# isp_mgr_helper.headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

MTKCAM_ISP_MGR_HELPER_PATH   := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)

$(info isp_mgr_helper.headers MTKCAM_ISP_MGR_HELPER_PATH=$(MTKCAM_ISP_MGR_HELPER_PATH))

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ISP_MGR_HELPER_PATH)/isp_mgr_helper
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_mgr_helper
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_mgr_helper/msyuv_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_mgr_helper/msyuv_mgr/fw_msyuv
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_mgr_helper/msyuv_mgr/fw_msyuv/regtbl
#------------------ip base new include path-----------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_INCLUDE)

# v4l2 -----------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ISP_HAL_PATH)/src
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ISP_HAL_PATH)/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include/fw_me
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/common/aiseg

#utils
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/external/aee/binary/inc

#-----------------------------------------------------------

LOCAL_MODULE := libcam.isp_mgr_helper.headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)



################################################################################
# isp_custom_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
#for MTKCAM_PATH_CUSTOM_PLATFORM env
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_CUSTOM)/hal/camera_3a/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/mtkcam
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/cam
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/camera/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/camera_3a
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/camera_3a/inc

LOCAL_MODULE := libcam.isp.custom.headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)


################################################################################
# isptuning_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
#for MTKCAM_ALGO_INCLUDE env
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ALGO_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libfdft_lib/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libInlineCompGyro_lib/libcamalgo.InlineCompGyro/$(MTKCAM_TARGET_BOARD_PLATFORM)/include

LOCAL_MODULE := libcam.isp.dynamic.alg.headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# libcam.isptuning.v4l2
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/modulecfg_$(MTKCAM_TARGET_BOARD_PLATFORM).mk

MTKCAM_ISP_HAL_PATH   := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal

$(info "=======================isp_mgr_helper============================")
$(info "TOP=$(TOP)")
$(info "MTKCAM_INCLUDE=$(MTKCAM_INCLUDE)")
$(info "MTK_PATH_SOURCE=$(MTK_PATH_SOURCE)")
$(info "MTK_PATH_COMMON=$(MTK_PATH_COMMON)")
$(info "MTKCAM_PATH_CUSTOM_PLATFORM=$(MTKCAM_PATH_CUSTOM_PLATFORM)")
$(info "MTKCAM_ALGO_INCLUDE=$(MTKCAM_ALGO_INCLUDE)")
$(info "MTKCAM_PATH_CUSTOM_PLATFORM=$(MTKCAM_PATH_CUSTOM_PLATFORM)")
$(info "MTKCAM_TARGET_BOARD_PLATFORM=$(MTKCAM_TARGET_BOARD_PLATFORM)")
$(info "MTKCAM_INCLUDE=$(MTKCAM_DRV_INCLUDE)")
$(info "========================isp_mgr_helper============================")

#-----------------------------------------------------------
# dynamic and tone mgrs

LOCAL_SRC_FILES += ccm_mgr/ccm_mgr.cpp
LOCAL_SRC_FILES += gma_mgr/gma_mgr.cpp
LOCAL_SRC_FILES += ggm_mgr/ggm_mgr.cpp
LOCAL_SRC_FILES += tnr_mgr/tnr_mgr.cpp
LOCAL_SRC_FILES += mm_mgr/mm_mgr.cpp
LOCAL_SRC_FILES += me_mgr/me_mgr.cpp
LOCAL_SRC_FILES += tnc_mgr/tnc_mgr.cpp
LOCAL_SRC_FILES += msyuv_mgr/msyuv_mgr.cpp
LOCAL_SRC_FILES += msyuv_mgr/msyuv_sw2hw.cpp
LOCAL_SRC_FILES += msyuv_mgr/fw_msyuv/fw_msyuv.cpp
LOCAL_SRC_FILES += fus_mgr/fus_mgr.cpp
LOCAL_SRC_FILES += hlr_mgr/hlr_mgr.cpp
LOCAL_SRC_FILES += isplsc_mgr/isplsc_mgr.cpp
LOCAL_SRC_FILES += isplsc_mgr/isplsc_mgr_custom.cpp
LOCAL_SRC_FILES += ispltm_mgr/ispltm_mgr.cpp
LOCAL_SRC_FILES += ispme_tcy_mgr/ispme_tcy_mgr.cpp
LOCAL_SRC_FILES += rnr_mgr/rnr_mgr.cpp
LOCAL_SRC_FILES += ai_color_mgr/ai_color_mgr.cpp
LOCAL_SRC_FILES += ai_color_mgr/ai_color_util.cpp
LOCAL_SRC_FILES += face_mgr/face_mgr.cpp
LOCAL_SRC_FILES += cac_mgr/cac_mgr.cpp
LOCAL_SRC_FILES += ic_gyro_mgr/ic_gyro_mgr.cpp
LOCAL_SRC_FILES += ic_gyro_mgr/ic_gyro_util.cpp
LOCAL_SRC_FILES += dynobc_mgr/dynobc_mgr.cpp

#v4l2 Utility
LOCAL_SRC_FILES += ../../utils/Buffer.cpp
LOCAL_SRC_FILES += ../../utils/Properties.cpp

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

#header library
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers libcam.isp.dynamic.alg.headers
LOCAL_HEADER_LIBRARIES += libispinterpreter_mtkcam_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libinterpolation_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers

#custom
LOCAL_HEADER_LIBRARIES += libcam.isp.custom.headers
#atms
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL libDBAccessor_ISP

#cache
LOCAL_HEADER_LIBRARIES += libcam_tuning_cache_mgr_v4l2_headers

#utils
LOCAL_HEADER_LIBRARIES += libutils_headers liblog_headers mtkcam_interfaces_headers

#debug aaa param
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers

#3a
LOCAL_HEADER_LIBRARIES += libmgr3a_adapt_headers libcam_ae_v4l2_headers libmtkcam_hal3a_headers liblscmgr_headers

#shading
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.lsctbl.v4l2
LOCAL_SHARED_LIBRARIES += libcamalgo.lsc

#algo
LOCAL_HEADER_LIBRARIES += libcamalgo.mcnr_headers

#fd
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6897 mt6989))
#cac
LOCAL_SHARED_LIBRARIES += libcamalgo.cac
endif

#ic gyro
LOCAL_SHARED_LIBRARIES += libcamalgo.InlineCompGyro

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_CFLAGS += -DISP_VER=\"$(ISPHAL_MAJOR_VER)\"
LOCAL_CFLAGS += -DMTKCAM_TARGET_BOARD_PLATFORM=\"$(MTKCAM_TARGET_BOARD_PLATFORM)\"
#

ifeq ($(HAVE_AEE_FEATURE),yes)
    LOCAL_CFLAGS += -DHAVE_AEE_FEATURE
endif
ifeq ($(MTK_CAM_FISHEYE_SUPPORT),yes)
    LOCAL_CFLAGS += -DFISHEYE_SUPPORT
endif

#for user_load judgment
ifeq ($(TARGET_BUILD_VARIANT), user)
LOCAL_CFLAGS += -DIS_BUILD_USER=1
else
LOCAL_CFLAGS += -DIS_BUILD_USER=0
endif

#v4l2 result pool
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)

PLATFORM_NUM = $(shell echo $(MTKCAM_TARGET_BOARD_PLATFORM) | sed 's/[^0-9]//g')
LOCAL_CFLAGS += -DPLATFORM_NUM=$(PLATFORM_NUM)
$(info "ISP_MGR_PLATFORM_NUM=$(PLATFORM_NUM)")

-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/modulecfg_$(MTKCAM_TARGET_BOARD_PLATFORM).mk
LOCAL_CFLAGS += -DEN_CSMCS_D1=$(EN_CSMCS_D1)
LOCAL_CFLAGS += -DEN_DEFAULT_FORCE_GMM=$(EN_DEFAULT_FORCE_GMM)

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
LOCAL_CFLAGS += -Wno-macro-redefined
LOCAL_CFLAGS += -Wno-unused-parameter

$(info "CAC_MGR EN_CAC_R1=$(EN_CAC_R1)")
$(info "CAC_MGR EN_CAC_T1=$(EN_CAC_T1)")

LOCAL_CFLAGS += -DEN_CAC_R1=$(EN_CAC_R1)
LOCAL_CFLAGS += -DEN_CAC_T1=$(EN_CAC_T1)

#-----------------------------------------------------------
#utils
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils

#metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata

#ULOG
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

#algo aosp log
LOCAL_SHARED_LIBRARIES += libalgo.aosp.log

#For AEE
# ifeq ($(HAVE_AEE_FEATURE),yes)
#     LOCAL_SHARED_LIBRARIES += libaedv
# endif

#fpga
ifeq ($(BUILD_MTK_LDVT),yes)
LOCAL_CFLAGS += -DUSING_MTK_LDVT
endif

#interpolation algorithms
LOCAL_SHARED_LIBRARIES += libispfeature_mtkcam.v4l2

#algorithms interpreter
LOCAL_SHARED_LIBRARIES += libispinterpreter_mtkcam

#tone algorithms
LOCAL_SHARED_LIBRARIES += libaaa_gma
LOCAL_SHARED_LIBRARIES += libaaa_tnc
LOCAL_SHARED_LIBRARIES += libcamalgo.fus
LOCAL_SHARED_LIBRARIES += libcamalgo.mcnr
LOCAL_SHARED_LIBRARIES += libaaa_ltm libaaa_ltmx libaaa_toneutil
LOCAL_SHARED_LIBRARIES += libcam.fw_me_tcy
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcamalgo.c3d

#atms
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
LOCAL_SHARED_LIBRARIES += libmtkcam.atmseventmgr

#custom
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libcameracustom_camera_db_ext

# stat
LOCAL_SHARED_LIBRARIES += lib3a.stat

#-----------------------------------------------------------
#
LOCAL_MODULE := libcam.isptuning.v4l2
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk


#--------------------------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)
#include $(MTKCAM_STATIC_LIBRARY)

################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))

