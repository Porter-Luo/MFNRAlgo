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

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6879 mt6895 mt6983))
    ISPHAL_MAJOR_VER  := v2
    ISPHAL_MINOR_VER  := 0
    INTERPOLATION_FOLDER := isp71
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886 mt6897 mt6989 mt6878))
    ISPHAL_MAJOR_VER  := v3
    ISPHAL_MINOR_VER  := 0
    INTERPOLATION_FOLDER := $(ISPHAL_MINOR_VER)
else
    ISPHAL_MAJOR_VER  := v2
    ISPHAL_MINOR_VER  := 0
    INTERPOLATION_FOLDER := isp71
endif
#-----------------------------------------------------------
MTKCAM_3A_PATH        := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/
MTKCAM_3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/
MTKCAM_ISP_HAL_PATH   := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal
#-----------------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/main/acdk
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal/aaa_hal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include/cct
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/include

#for ISP
# LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ISP_HAL_PATH)/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/v2/0
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libccu_lib/lib3a.ccu.headers/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include/

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/lib/lib3alog
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/ccu/$(MTKCAM_TARGET_BOARD_PLATFORM)/ver1/drv/src/ccuif/src

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/liblsc_lib/libcamalgo.lsc/$(MTKCAM_TARGET_BOARD_PLATFORM)/include

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_COMMON)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/acdk
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/acdk/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/cam
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/cam/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_DRV_INCLUDE)
#For BuildInTypes.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/def
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_COMMON)/kernel/imgsensor/inc
#For AEPlineTable.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/custom
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_COMMON)/hal/inc/custom/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_ALGO_INCLUDE)
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_ALGO_INCLUDE)/libflicker
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_ALGO_INCLUDE)/lib3a
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_ALGO_INCLUDE)/libfdft
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_ALGO_INCLUDE)/libsync3a
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_ALGO_LSC_INCLUDE)
#
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/drv/src/isp/$(MTKCAM_AAA_PLATFORM)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/drv/src/isp/$(MTKCAM_AAA_PLATFORM)/tuning/drv
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/drv/src/sensor/$(COMMON_TGT_BD_PLATFORM)
#
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/buf_mgr
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/flash_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_COMMON_PATH)/flash_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/isp_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/ispdrv_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/lsc_mgr/lsc_mtk
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/nvram_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/awb_mgr
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_COMMON_PATH)/af_hal/af_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/af_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/af_mgr/af_cxu
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/isp_config
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/ae_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/sensor_mgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_PATH)/ResultBufMgr
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_COMMON_PATH)/hal3a/$(MTKCAM_COMMON_HAL3A_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_3A_COMMON_PATH)/hal3a/$(MTKCAM_COMMON_HAL3A_VERSION)/ResultPool
#
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/device/mediatek/vendor/camera/kernel-headers
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/cgen/cfgfileinc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/drv/include/$(MTKCAM_DRV_PLATFORM)/drv

LOCAL_MODULE := cct_svr_v4l2_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
# -include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/lsc_mgr/lsc_mgr_dft/lsc.mk
#-----------------------------------------------------------

#-----------------------------------------------------------
MTKCAM_3A_PATH        := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/
MTKCAM_3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/

#-----------------------Source File----------------------------
LOCAL_SRC_FILES += cct_server.cpp
LOCAL_SRC_FILES += cct_op_handle.cpp
LOCAL_SRC_FILES += cctsvr_if.cpp
# for calibration
LOCAL_SRC_FILES += cct_imgtool.cpp

#----------------Header Lib-------------------------
LOCAL_HEADER_LIBRARIES += cct_svr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_flickerhal_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers libmgr3a_adapt_headers libhal3a_utils_headers libmtkcam_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers liblscmgr_headers
LOCAL_HEADER_LIBRARIES += libcam_ae_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam_awb_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.flash.v4l2_headers libcam.hal3a.v3.flicker.v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.afassitmgr_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers libcam.isp.custom.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_topcontrol_v4l2_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libcameracustom.ae_flow.headers
#------------------Flags------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DPLATFORM_ID=$(subst mt,,$(MTKCAM_TARGET_BOARD_PLATFORM))
LOCAL_CFLAGS += -DCAM_SW_VERSION=$(subst ver,,$(MTK_CAM_SW_VERSION))

ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), mt6775)
LOCAL_CFLAGS += -Dmt6775
endif

# Shading cal fail cause by the difference ILscMgr.h interface be seen by hal3a.so and cct_srv.so
# sync the define in Android.mk
LOCAL_CFLAGS += -DCAM3_3A_ISP_30_EN=$(MTKCAM_IS_ISP_30_PLATFORM)
LOCAL_CFLAGS += -DCAM3_3A_ISP_40_EN=$(MTKCAM_IS_ISP_40_PLATFORM)
LOCAL_CFLAGS += -DCAM3_3A_ISP_50_EN=$(MTKCAM_IS_ISP_50_PLATFORM)
LOCAL_CFLAGS += -DCAM3_3A_IP_BASE=$(MTKCAM_IS_IP_BASE)
LOCAL_CFLAGS += -DPLATFORM_$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
LOCAL_CFLAGS += -Wno-missing-declarations
LOCAL_CFLAGS += -Wno-macro-redefined
#--------------------Link Library---------------------------
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libdl
LOCAL_SHARED_LIBRARIES += libc++
LOCAL_SHARED_LIBRARIES += lib3a.awb.core
LOCAL_SHARED_LIBRARIES += lib3a.awbsync
LOCAL_SHARED_LIBRARIES += lib3a.ae
LOCAL_SHARED_LIBRARIES += lib3a.ae.pipe
LOCAL_SHARED_LIBRARIES += lib3a.aishutter
LOCAL_SHARED_LIBRARIES += lib3a.af.core
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft

LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata

LOCAL_SHARED_LIBRARIES += libcamalgo.lsc
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.ae.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.awb_v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.stt_v4l2
LOCAL_SHARED_LIBRARIES += libcam.afmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.afassitmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flash.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.sensor.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flicker.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lscMgrApi

LOCAL_SHARED_LIBRARIES += libcam.hal3a
LOCAL_SHARED_LIBRARIES += libmgr3a.adapt
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += lib3a.custom.ae
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
LOCAL_SHARED_LIBRARIES += libmtkcam.atmseventmgr
LOCAL_SHARED_LIBRARIES += libcameracustom

LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.lsctbl.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.imp.v4l2

LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp

LOCAL_SHARED_LIBRARIES += lib3a.stat

LOCAL_STATIC_LIBRARIES += lib3a.ccu.headers
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils

#-----------------------------------------------------------
LOCAL_PRELINK_MODULE := false

LOCAL_MODULE := libcam.hal3a.cctsvr.v4l2
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
#-----------------------------------------------------------

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)
#
include $(call all-makefiles-under,$(LOCAL_PATH))
