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
# -----------------------------------------------------------------------------
# Header Library
# -----------------------------------------------------------------------------
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam.plugin.mfnr_headers

LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)

include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------
LOCAL_SRC_FILES += MFNRImpl.cpp
LOCAL_SRC_FILES += AddAlgo/MFNRCoupledSelector.cpp
LOCAL_SRC_FILES += AddAlgo/MFNRAlgo-lite/MFNRAlgoLite.cpp
LOCAL_SRC_FILES += AddAlgo/RawConditioner/RawConditioner.cpp
LOCAL_SRC_FILES += AddAlgo/YuvPostAlgo/YuvPostPipeline.cpp
LOCAL_SRC_FILES += AddAlgo/YuvPostAlgo/YuvPostAlgo.c
LOCAL_SRC_FILES += MFNRShotInfo/MFNRShotInfo.cpp
LOCAL_SRC_FILES += MFNRMonitor/MFNRMonitor.cpp

LOCAL_SRC_FILES += MFNRCapability/MFNRCapability_Basic.cpp
LOCAL_SRC_FILES += MFNRCapability/MFNRCapability_v5_0.cpp
LOCAL_SRC_FILES += MFNRCapability/MFNRCapability_v6_0.cpp
LOCAL_SRC_FILES += MFNRCapability/MFNRCapability_v7_0.cpp
LOCAL_SRC_FILES += MFNRCapability/MFNRCapabilityFactory.cpp
LOCAL_SRC_FILES += MFNRBufferManager/MFNRBufferManager_Basic.cpp
LOCAL_SRC_FILES += MFNRBufferManager/MFNRBufferManager_v5_0.cpp
LOCAL_SRC_FILES += MFNRBufferManager/MFNRBufferManager_v7_0.cpp
LOCAL_SRC_FILES += MFNRBufferManager/MFNRBufferManager_v7_2.cpp
LOCAL_SRC_FILES += MFNRBufferManager/MFNRBufferManagerFactory.cpp
#-----------------------------------------------------------
#
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#
ifdef MTK_CAM_MFB_MAX_FRAME
LOCAL_CFLAGS += -DMFB_MAX_FRAME=$(MTK_CAM_MFB_MAX_FRAME)
endif
#
ifdef MTK_CAM_MFB_SUPPORT
LOCAL_CFLAGS += -DMFB_SUPPORT=$(MTK_CAM_MFB_SUPPORT)
endif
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
LOCAL_SHARED_LIBRARIES += libmtkcam_streamutils
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_exif
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += lib_bsscore
#LOCAL_SHARED_LIBRARIES += libmtkcam_thirdparty
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES := libmtkcam_core_headers libutils_headers liblog_headers libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.plugin.mfnr_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libbsscore_headers
#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam.plugin.mfnr
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
include $(MTKCAM_STATIC_LIBRARY)

ifndef MTK_MFNR_ADDALGO_TUNING_PREBUILTS_DEFINED
MTK_MFNR_ADDALGO_TUNING_PREBUILTS_DEFINED := true

include $(CLEAR_VARS)
LOCAL_MODULE := mfnr_rawconditioner_tuning_conf
LOCAL_MODULE_STEM := rawconditioner_tuning.conf
LOCAL_MODULE_CLASS := ETC
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_SRC_FILES := AddAlgo/RawConditioner/rawconditioner_tuning.conf
LOCAL_MODULE_RELATIVE_PATH := camera
include $(BUILD_PREBUILT)

include $(CLEAR_VARS)
LOCAL_MODULE := mfnr_lite_tuning_conf
LOCAL_MODULE_STEM := mfnr_lite_tuning.conf
LOCAL_MODULE_CLASS := ETC
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_SRC_FILES := AddAlgo/MFNRAlgo-lite/mfnr_lite_tuning.conf
LOCAL_MODULE_RELATIVE_PATH := camera
include $(BUILD_PREBUILT)

include $(CLEAR_VARS)
LOCAL_MODULE := mfnr_yuv_post_tuning_conf
LOCAL_MODULE_STEM := yuv_post_tuning.conf
LOCAL_MODULE_CLASS := ETC
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_SRC_FILES := AddAlgo/YuvPostAlgo/yuv_post_tuning.conf
LOCAL_MODULE_RELATIVE_PATH := camera
include $(BUILD_PREBUILT)

endif

################################################################################

################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
#LOCAL_PATH := $(call my-dir)
#include $(call all-subdir-makefiles)
