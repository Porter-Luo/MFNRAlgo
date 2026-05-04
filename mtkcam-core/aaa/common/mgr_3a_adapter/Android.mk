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
# LOCAL_MODULE := libhal3a_datapool_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk

#for meta buffer header
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_DRV_INCLUDE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam/drv/include/$(MTKCAM_DRV_PLATFORM)/drv
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_feature
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam/aaa/source/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl

LOCAL_MODULE := libmgr3a_adapt_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# LOCAL_MODULE := libcam.hal3a
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += MgrOutputCtrl.cpp
LOCAL_SRC_FILES += AeMgrAdapt.cpp
LOCAL_SRC_FILES += AeMgrAdaptCustom.cpp
LOCAL_SRC_FILES += AwbMgrAdapt.cpp
LOCAL_SRC_FILES += OffAwbMgrAdapt.cpp
LOCAL_SRC_FILES += LscMgrAdapt.cpp
LOCAL_SRC_FILES += FlashMgrAdapt.cpp
LOCAL_SRC_FILES += FlickerMgrAdapt.cpp
LOCAL_SRC_FILES += ToneMgrAdapt.cpp
LOCAL_SRC_FILES += SttMgrAdapt.cpp
LOCAL_SRC_FILES += Ai3aMgrAdapt.cpp
LOCAL_SRC_FILES += SensorMgrAdapt.cpp
LOCAL_SRC_FILES += IrMgrAdapt.cpp
LOCAL_SRC_FILES += SttMgrOutputCtrl.cpp
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886))
# ISP7.1 & ISP7S
LOCAL_SRC_FILES += isp7/AfMgrAdapt.cpp
LOCAL_SRC_FILES += isp7/AfAssistMgrAdapt.cpp
else
# since ISP7SP
LOCAL_SRC_FILES += isp7sp/AfMgrAdapt.cpp
LOCAL_SRC_FILES += isp7sp/AfAssistMgrAdapt.cpp
endif

# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers libhal3a_utils_headers libmgr3a_adapt_headers
LOCAL_HEADER_LIBRARIES += libcam_ae_v4l2_headers libcam_awb_v4l2_headers libcam_stt_v4l2_headers libhal3a_v4l2test_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.flash.v4l2_headers mtkcam_interfaces_headers libcam.hal3a.v3.flicker.v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.afassitmgr_headers libcamera.custom.af_assist_pdp_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libaishutter_headers liblscmgr_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcameracustom.af_flow.headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcameracustom.ae_flow.headers
LOCAL_HEADER_LIBRARIES += libcameracustom.awb_flow.headers
LOCAL_HEADER_LIBRARIES += libcameracustom.stt_flow.headers
# aaa_hal_custom
LOCAL_HEADER_LIBRARIES += libmtkcam_custom_headers

LOCAL_CFLAGS += -save-temps=obj
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
else
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
endif
# for AIAWB feature option
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
# for STT platform info
ifeq ($(ISPHAL_MAJOR_VER), v3)
LOCAL_CFLAGS += -DSTTPLATFORM_ISP7S
else ifeq ($(ISPHAL_MAJOR_VER), v2)
LOCAL_CFLAGS += -DSTTPLATFORM_ISP71
endif
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DPLATFORM_ISP7SP
endif

LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
# for Stereo Feature
LOCAL_SHARED_LIBRARIES += lib3a.awbsync

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcutils libutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += lib3a.ae
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += lib3a.custom.ae.flow
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += lib3a.awb.core
LOCAL_SHARED_LIBRARIES += lib3a.af.core
LOCAL_SHARED_LIBRARIES += lib3a.aishutter
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flash.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.ae.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.awb_v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.stt_v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lscMgrApi
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flicker.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcam.hal3a.afassitmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.pdstatmgr
LOCAL_SHARED_LIBRARIES += libcamera.custom.af_assist_pdp
LOCAL_SHARED_LIBRARIES += libcam.afmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libaaa_ltm
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.tone.mgr.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.ai3a_v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.sensor.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.ir.v4l2
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libaaa_feature
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
# #-----------------------------------------------------------
LOCAL_MODULE := libmgr3a.adapt
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
# #-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
