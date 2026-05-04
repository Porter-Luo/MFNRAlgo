# Copyright Statement:
#
# This software/firmware and related documentation ("MediaTek Software") are
# protected under relevant copyright laws. The information contained herein
# is confidential and proprietary to MediaTek Inc. and/or its licensors.
# Without the prior written permission of MediaTek inc. and/or its licensors,
# any reproduction, modification, use or disclosure of MediaTek Software,
# and information contained herein, in whole or in part, shall be strictly prohibited.

# MediaTek Inc. (C) 2020. All rights reserved.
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
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/imgstream/imgstream.mk

#-----------------------------------------------------------
LOCAL_CFLAGS += $(IMGSTREAM_CFLAGS)

ifeq (,$(filter $(strip $(IMGSTREAM_ISP_VERSION)), 7.0 7.1))
### ISP7S and above (excluding ISP7.0 and ISP7.1)
LOCAL_CFLAGS += -Werror
endif

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
#
LOCAL_HEADER_LIBRARIES += libimgstream-drv-headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_HEADER_LIBRARIES += libimgstream-drv-internal_headers.$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_HEADER_LIBRARIES += libimgsys_cmtheader
LOCAL_HEADER_LIBRARIES += libimgsys_v4l2header
#$(info "Info Marvin Just for Test LOCAL_PATH is $(LOCAL_PATH)")
#$(info "Info Marvin Just for Test platform is $(MTKCAM_TARGET_BOARD_PLATFORM)")

#-----------------------------------------------------------
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt1234 mt5678))
### Platform-specific customization for mt1234 and mt5678
###

else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt1111 mt2222))
### Platform-specific customization for mt1111 and mt2222
###

else
### Default platforms
###
  LOCAL_SRC_FILES += $(IMGSTREAM_ISP_VERSION)/$(MTKCAM_TARGET_BOARD_PLATFORM)/ModuleFunc.cpp
  LOCAL_SRC_FILES += $(IMGSTREAM_ISP_VERSION)/$(MTKCAM_TARGET_BOARD_PLATFORM)/ModuleQuery.cpp
  LOCAL_SRC_FILES += $(IMGSTREAM_ISP_VERSION)/CtrlMeta-ISP.cpp
  LOCAL_SRC_FILES += $(IMGSTREAM_ISP_VERSION)/Topology.cpp
  # default version
  LOCAL_SRC_FILES += default/DefaultTopology.cpp
  LOCAL_SRC_FILES += default/ImagePipe.cpp
  LOCAL_SRC_FILES += default/ImgS-MediaConfigs.cpp
  LOCAL_SRC_FILES += default/ImgS-swconfigs.cpp
  # hw
  LOCAL_SRC_FILES += hw/CtrlMeta.cpp
  LOCAL_SRC_FILES += hw/DirectLinkTable.cpp
  LOCAL_SRC_FILES += hw/ModuleCommon.cpp
  LOCAL_SRC_FILES += hw/ModuleFunc.cpp
  LOCAL_SRC_FILES += hw/TuningMeta.cpp
  # kernel-headers
  LOCAL_SRC_FILES += kernel/BufInfo.cpp
  LOCAL_SRC_FILES += kernel/DescBuf.cpp
endif

#-----------------------------------------------------------
ifneq (,$(filter $(strip $(IMGSTREAM_ISP_VERSION)), 7.0 7.1))
### ISP7.0 and ISP7.1
  LOCAL_SRC_FILES += $(IMGSTREAM_ISP_VERSION)/Tuning_Helper.cpp
  LOCAL_SRC_FILES += hw/LegacyTuningHelper.cpp
else
### ISP7S and above
  LOCAL_SRC_FILES += hw/NullTuningHelper.cpp
endif

#-----------------------------------------------------------
ifneq (,$(filter $(strip $(IMGSTREAM_ISP_VERSION)), 7.0))
### ISP7.0
  LOCAL_SRC_FILES += $(IMGSTREAM_ISP_VERSION)/$(MTKCAM_TARGET_BOARD_PLATFORM)/ImgS-swconfigs-overrides.cpp
else
### ISP7.1 and above
  LOCAL_SRC_FILES += default/ImgS-swconfigs-overrides.cpp
  LOCAL_SRC_FILES += hw/CtrlMeta-Common.cpp
endif

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libcutils liblog libutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

LOCAL_SHARED_LIBRARIES += libimgsys_cmt
LOCAL_SHARED_LIBRARIES += libimgsys_v4l2

#-----------------------------------------------------------
LOCAL_MODULE := libimgstream-drv
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)


################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))
