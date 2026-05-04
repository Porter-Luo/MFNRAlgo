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
ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)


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
ifeq ($(MTKCAM_IP_BASE),1)                                                   #[FIXME]

#-----------------------------------------------------------
LOCAL_SRC_FILES += HwInfoHelper.cpp
LOCAL_SRC_FILES += HwTransform.cpp
LOCAL_SRC_FILES += ResourceConcurrency.cpp
LOCAL_SRC_FILES += PlugProcessing/PlugProcessing.cpp
LOCAL_SRC_FILES += PlugProcessing/PlugProcessingBase.cpp
LOCAL_SRC_FILES += PlugProcessing/PlugProcessingBasic.cpp
LOCAL_SRC_FILES += PlugProcessing/PlugProcessingFCell.cpp
LOCAL_SRC_FILES += FDContainer/FDContainer.cpp
# LOCAL_SRC_FILES += FVContainer/FVContainer.cpp
LOCAL_SRC_FILES += FaceIQContainer/FaceIQContainer.cpp
LOCAL_SRC_FILES += GenericContainer/GenericContainer.cpp
#LOCAL_SRC_FILES += PowerOnOffController/PowerOnOffController.cpp
ifneq ($(strip $(MTK_CAM_BSS_SUPPORT)),0)
ifneq ($(PLATFORM), $(filter $(PLATFORM),mt6761))
LOCAL_SRC_FILES += BssContainer/BssContainer.cpp
endif
else ifneq ($(strip $(MTK_CAM_MFB_SUPPORT)),0)
ifneq ($(PLATFORM), $(filter $(PLATFORM),mt6761))
LOCAL_SRC_FILES += BssContainer/BssContainer.cpp
endif
endif
LOCAL_SRC_FILES += OrientationProvider.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#

#-----------------------------------------------------------
LOCAL_WHOLE_STATIC_LIBRARIES +=
#
LOCAL_STATIC_LIBRARIES +=

LOCAL_CFLAGS += -DUSE_UFO

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
#
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
#
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils # SensorListener
#
LOCAL_SHARED_LIBRARIES += libhwbinder
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata

ifneq ($(strip $(MTK_CAM_BSS_SUPPORT)),0)
ifneq ($(PLATFORM), $(filter $(PLATFORM),mt6761))
LOCAL_SHARED_LIBRARIES += libcamalgo.bss
LOCAL_SHARED_LIBRARIES += libcamalgo.BSSwrapper
endif
else ifneq ($(strip $(MTK_CAM_MFB_SUPPORT)),0)
ifneq ($(PLATFORM), $(filter $(PLATFORM),mt6761))
LOCAL_SHARED_LIBRARIES += libcamalgo.mfnr
LOCAL_SHARED_LIBRARIES += libcamalgo.BSSwrapper
endif
endif

# add for OrientationProvider
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider

#-----------------------------------------------------------
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libmtkcam_hwutils
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)


################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))

endif
endif
