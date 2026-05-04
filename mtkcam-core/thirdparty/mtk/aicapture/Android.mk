# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.
# MediaTek Inc. (C) 2018. All rights reserved.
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
LOCAL_SRC_FILES += AinrPlugin.cpp
LOCAL_SRC_FILES += AinrCtrler.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

#-----------------------------------------------------------
LOCAL_STATIC_LIBRARIES +=
#
LOCAL_WHOLE_STATIC_LIBRARIES +=

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_pipeline
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libaicapturecore
LOCAL_SHARED_LIBRARIES += libcamalgo.mfnr
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += lib_bsscore
LOCAL_SHARED_LIBRARIES += libcamalgo.BSSwrapper
LOCAL_SHARED_LIBRARIES += libcam.feature_utils

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES := libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += liblog_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libaicapture.algo_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers
LOCAL_HEADER_LIBRARIES += libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libaicapturecore_headers
LOCAL_HEADER_LIBRARIES += libcam.feature_utils_headers

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam.plugin.ainr
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
include $(MTKCAM_STATIC_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------
LOCAL_SRC_FILES += AihdrPlugin.cpp
LOCAL_SRC_FILES += AihdrCtrler.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

#-----------------------------------------------------------
LOCAL_STATIC_LIBRARIES +=
#
LOCAL_WHOLE_STATIC_LIBRARIES +=

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_pipeline
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libaicapturecore
LOCAL_SHARED_LIBRARIES += libcamalgo.mfnr
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += lib_bsscore
LOCAL_SHARED_LIBRARIES += libcamalgo.BSSwrapper
LOCAL_SHARED_LIBRARIES += libcam.feature_utils

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES := libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += liblog_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libaicapture.algo_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers
LOCAL_HEADER_LIBRARIES += libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libaicapturecore_headers
LOCAL_HEADER_LIBRARIES += libcam.feature_utils_headers

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam.plugin.aihdr
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
include $(MTKCAM_STATIC_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/thirdparty/mtk/aicapture/$(MTKCAM_OPT_ISP_VER)/include/
ifneq ($(strip $(MTKCAM_HAVE_AISHUTTER2_SUPPORT)),0)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/libcamera_feature/libais2_lib/libcamalgo.ais2/$(MTKCAM_TARGET_BOARD_PLATFORM)/include_ais2/
endif

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam.plugin.aishutter2_header
include $(MTKCAM_BUILD_HEADER_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------
AISHUTTER2_UT := 0

#-----------------------------------------------------------
LOCAL_SRC_FILES += AiShutter2Plugin.cpp
LOCAL_SRC_FILES += AiShutter2Ctrler.cpp
LOCAL_SRC_FILES += $(MTKCAM_OPT_ISP_VER)/AiShutter2Selector.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DAISHUTTER2_UT=$(AISHUTTER2_UT)
LOCAL_CFLAGS += -DMTKCAM_OPT_ISP_VER=$(MTKCAM_OPT_ISP_VER)

#-----------------------------------------------------------
LOCAL_STATIC_LIBRARIES +=
#
LOCAL_WHOLE_STATIC_LIBRARIES +=

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_pipeline
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libaicapturecore
LOCAL_SHARED_LIBRARIES += libcamalgo.mfnr
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libcamalgo.ais2
LOCAL_SHARED_LIBRARIES += lib_bsscore
LOCAL_SHARED_LIBRARIES += libcamalgo.BSSwrapper
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES := libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += liblog_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers
LOCAL_HEADER_LIBRARIES += libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libaicapturecore_headers
LOCAL_HEADER_LIBRARIES += libcam.feature_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_android_base_folder_header
LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers

#-----------------------------------------------------------
#AWB2.0
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_HEADER_LIBRARIES += libisphal_headers

LOCAL_SHARED_LIBRARIES += libmgr3a.adapt

LOCAL_SHARED_LIBRARIES += libcam.hal3a.afassitmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.ae.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.awb_v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flash.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flicker.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.sensor.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.stt_v4l2
LOCAL_SHARED_LIBRARIES += libcam.afmgr
LOCAL_SHARED_LIBRARIES += lib3a.af.core
LOCAL_SHARED_LIBRARIES += lib3a.awbsync
LOCAL_SHARED_LIBRARIES += lib3a.flash

LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers liblscmgr_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.plugin.aishutter2_header

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam.plugin.aishutter2
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
include $(MTKCAM_STATIC_LIBRARY)
################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
