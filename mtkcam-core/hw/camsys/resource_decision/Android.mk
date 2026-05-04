# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2022. All rights reserved.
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

# define validator version
DEFINED_ISP_PLATFORM := mt6985 mt6897 mt6989 mt6878

APPLIED_VERSION := default
ifneq (, $(findstring $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), $(DEFINED_ISP_PLATFORM)))
  APPLIED_VERSION := $(MTKCAM_TARGET_BOARD_PLATFORM)
endif
$(info "Applied version is $(APPLIED_VERSION)")

# flag for enable timebomb
ifeq ($(TARGET_BUILD_VARIANT),userdebug)
  LOCAL_CFLAGS += -DIS_DEBUG_LOAD=true
else
  LOCAL_CFLAGS += -DIS_DEBUG_LOAD=false
endif

PLATFORM_NUM = $(shell echo $(MTKCAM_TARGET_BOARD_PLATFORM) | sed 's/[^0-9]//g')
LOCAL_CFLAGS += -DPLATFORM_NUM=$(PLATFORM_NUM)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------

LOCAL_SRC_FILES += ResourceDecisionImp.cpp
LOCAL_SRC_FILES += ScenarioTableParser.cpp
LOCAL_SRC_FILES += scenario_table/$(APPLIED_VERSION)/ScenarioTable.cpp
LOCAL_SRC_FILES += evaluator/ResourceEvaluator.cpp
LOCAL_SRC_FILES += evaluator/validator/$(APPLIED_VERSION)/FeatureValidator.cpp
LOCAL_SRC_FILES += client/ResourceDecisionClientBase.cpp
LOCAL_SRC_FILES += client/ResourceDecisionClient.cpp
LOCAL_SRC_FILES += client/ResourceDecisionClientTrybuild.cpp
LOCAL_SRC_FILES += client/generator/TryBuildParamGeneratorBasic.cpp
LOCAL_SRC_FILES += client/generator/TryBuildParamGeneratorPerf.cpp
LOCAL_SRC_FILES += client/generator/TryBuildParamGeneratorPerfEnhanced.cpp
LOCAL_SRC_FILES += client/ResourceInfoTable.cpp

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += nlohmann-json_headers
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CPPFLAGS += -fexceptions
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_pipemgr
LOCAL_SHARED_LIBRARIES += libmtkcam_pip
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_resourcedecision_custom
#-----------------------------------------------------------
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libmtkcam_resourcedecision
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
