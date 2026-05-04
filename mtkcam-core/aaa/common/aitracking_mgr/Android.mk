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

LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)
ifeq ($(MTK_CAM_AITRACKING_SUPPORT),yes)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include
else
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/dummy/include
endif
LOCAL_MODULE := AITrackingAF_MGR_headers
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
LOCAL_MODULE := AITrackingAF_DB_headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

LOCAL_SHARED_LIBRARIES += liblog libutils libcutils
LOCAL_SHARED_LIBRARIES += libcamalgo.utility
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

# for IspTuningCustom::GET_CAMERA_DB_PATH()
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers
LOCAL_HEADER_LIBRARIES += libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcameracustom.isp.headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libDBAccessor_ISP

ifeq ($(MTK_CAM_AITRACKING_SUPPORT),yes)
LOCAL_SRC_FILES += ai_trackingaf_mgr.cpp OThal.cpp
LOCAL_HEADER_LIBRARIES += AITrackingAF_MGR_headers
LOCAL_SHARED_LIBRARIES += libAIOTcore
LOCAL_SHARED_LIBRARIES += libAIODcore
else
LOCAL_SRC_FILES += dummy/ai_trackingaf_mgr.cpp
endif

LOCAL_CFLAGS += -DENABLE_ULOG=1
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils

LOCAL_DB_MODE := sql
LOCAL_ENABLE_ISP_3A_DATA_POOL := yes

ifeq ($(LOCAL_ENABLE_ISP_3A_DATA_POOL),yes)
LOCAL_CFLAGS += -DENABLE_ISP_3A_DATA_POOL=1
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

LOCAL_HEADER_LIBRARIES += libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
LOCAL_SHARED_LIBRARIES += lib3a.ae
LOCAL_SHARED_LIBRARIES += lib3a.stat

LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
else
LOCAL_CFLAGS += -DENABLE_ISP_3A_DATA_POOL=0
endif

ifeq ($(LOCAL_DB_MODE),sql)
# Load DB from sqlite directly.
LOCAL_CFLAGS += -DENABLE_DB_SQLITE=1
LOCAL_SHARED_LIBRARIES += libsqlite
LOCAL_SRC_FILES += parameters/param_handler.cpp
else if ($(LOCAL_DB_MODE),dbhandler)
# Load DB by using featurepolicy_dbhandler
LOCAL_CFLAGS += -DENABLE_DB_HANDLER=1
LOCAL_SHARED_LIBRARIES += libfeaturepolicy_dbhandler
endif #LOCAL_DB_MODE

#-----------------------------------------------------------
LOCAL_MODULE := libAITrackingAFMgr
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := both
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
