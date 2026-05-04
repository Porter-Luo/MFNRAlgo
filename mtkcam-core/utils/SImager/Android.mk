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
# libcam.iopipe.simager
#
################################################################################

LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)

MTKCAM_USE_LEGACY_JPEGHW := '1'

#-----------------------------------------------------------

#-----------------------------------------------------------
ifneq ($(BUILD_MTK_LDVT),yes)
LOCAL_SRC_FILES += ImageTransform/IImageTransformBridge.cpp
LOCAL_SRC_FILES += ImageTransform/ImageTransform.cpp
LOCAL_SRC_FILES += JpegCodec/IJpegCodecBridge.cpp
LOCAL_SRC_FILES += JpegCodec/JpegCodec.cpp
LOCAL_SRC_FILES += SImager.cpp
LOCAL_SRC_FILES += ISImagerBridge.cpp
LOCAL_SRC_FILES += HeifCodec/HeifCodec.cpp
else
MTKCAM_USE_LEGACY_JPEGHW := '0'
endif

#-----------------------------------------------------------
#
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/gralloc_extra/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
#
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/jpeg/include/enc
#
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/m4u/$(MTKCAM_TARGET_BOARD_PLATFORM)

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#
ifeq "'1'" "$(strip $(MTKCAM_USE_LEGACY_JPEGHW))"
# jpeg encoder
## m4u
LOCAL_CFLAGS += -DMTKCAM_USE_LEGACY_JPEGHW="1"
endif
#
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6799 mt6763 mt6758 mt6757 mt6771))
    LOCAL_CFLAGS += -DCZSUPPORT="1"
else
    LOCAL_CFLAGS += -DCZSUPPORT="0"
endif

#
#-----------------------------------------------------------
# image transform
LOCAL_SHARED_LIBRARIES += libJpgEncPipe
LOCAL_SHARED_LIBRARIES += libimgsys_main

# isphal
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

# heif
LOCAL_HEADER_LIBRARIES += libheichal_headers
LOCAL_HEADER_LIBRARIES += mtk_codec2_vcodec_headers

#bit true dump library
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils

# log
LOCAL_SHARED_LIBRARIES += libcutils liblog libutils libhardware libion
LOCAL_HEADER_LIBRARIES += libmtkcam_impl_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers

LOCAL_SHARED_LIBRARIES += libcam.halsensor

#ifneq ($(BUILD_MTK_LDVT),yes)
    LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
    LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils libmtkcam_imgbuf_v2
    LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
#endif

LOCAL_SHARED_LIBRARIES += libmtkcam_ulog libmtkcam.debugwrapper libheichal
LOCAL_SHARED_LIBRARIES += libdpframework
#-----------------------------------------------------------
#
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE := libmtkcam_simager
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#
include $(MTKCAM_SHARED_LIBRARY)

#
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
