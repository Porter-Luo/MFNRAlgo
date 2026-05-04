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

-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

#ifeq ($(MTKDPE_SUPPORT), 1)
#LOCAL_SRC_FILES += stream/EgnStream.cpp
LOCAL_SRC_FILES += hardware/dpe_drv.cpp
#LOCAL_SRC_FILES += hardware/ImgStream.cpp
#LOCAL_SRC_FILES += hardware/ImgStreamMgr.cpp
#LOCAL_SRC_FILES += hardware/FrameBufMgr.cpp
#LOCAL_SRC_FILES += hardware/v4l2/cam_dpe_v4l2.cpp
#endif

LOCAL_EXPORT_C_INCLUDE_DIRS:= \
        $(TOP)/$(LINUX_KERNEL_VERSION)/include/uapi \
        $(TOP)/system/memory/libion/kernel-headers/ \
        $(TOP)/system/memory/libion/include/ \
        $(TOP)/system/memory/libdmabufheap/include/BufferAllocator/ \


LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/include/mtlcam/utils/std


####
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
###


LOCAL_HEADER_LIBRARIES += mtk_kernel_headers.$(MTKCAM_TARGET_BOARD_PLATFORM)

LOCAL_HEADER_LIBRARIES += mtk_kernel_headers.common


#######################
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libhal3a_headers

LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_cache_mgr_v4l2_headers libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam_isphal_gtest_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers


############################


LOCAL_EXPORT_C_INCLUDE_DIRS  += $(TOP)/device/mediatek/vendor/camera/
$(info DPE_SUPPORT=$(TOP)/$(MTK_PATH_SOURCE))

#-----------------------------------------------------------
ifeq ($(TARGET_BUILD_VARIANT), user)
MTKCAM_LOGENABLE_DEFAULT   := 0
else
MTKCAM_LOGENABLE_DEFAULT   := 1
endif

#-----------------------------------------------------------
LOCAL_CFLAGS += -DMTKCAM_LOGENABLE_DEFAULT=$(MTKCAM_LOGENABLE_DEFAULT)
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers

#ifeq ($(MTKDPE_SUPPORT), 1)
#$(info FDVT_SUPPORT=$(MTKFDVT_SUPPORT))
LOCAL_STATIC_LIBRARIES +=
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libion
LOCAL_SHARED_LIBRARIES += libion_mtk
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libdmabufheap

#LOCAL_SHARED_LIBRARIES += libcutils liblog libutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

LOCAL_SHARED_LIBRARIES += libimgsys_cmt
LOCAL_SHARED_LIBRARIES += libimgsys_v4l2

LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils




#endif


#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_dpe_sp
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)
################################################################################
#
################################################################################
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam_dpe_headers_sp

LOCAL_EXPORT_C_INCLUDE_DIRS:=$(LOCAL_PATH)

include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)

#ifeq ($(MTKFDVT_SUPPORT), 1)
include $(call all-makefiles-under,$(LOCAL_PATH))
#endif
