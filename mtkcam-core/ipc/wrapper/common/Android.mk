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
# libmtkcam_ipc_wrapper_common_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk

MTKCAM_IPC_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/ipc

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/inc
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_IPC_ROOT_PATH)/common/inc
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_IPC_ROOT_PATH)/mtk/inc
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_IPC_ROOT_PATH)/mtk_ipc_fake

LOCAL_MODULE := libmtkcam_ipc_wrapper_common_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)




################################################################################
# libmtkcam_ipc_wrapper_common_server
################################################################################
include $(CLEAR_VARS)


MTKCAM_HAL3A_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_HAL3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
MTKCAM_HAL3A_HEADER_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
MTKCAM_IPC_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/ipc


LOCAL_C_INCLUDES += $(MTKCAM_C_INCLUDES)



#------------------- ISP Include -----------------------------------

LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include


LOCAL_SRC_FILES += src/IPCServerShmMgr.cpp


#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DMTK_IPC_SERVER_TEST


LOCAL_HEADER_LIBRARIES += libcutils_headers
LOCAL_HEADER_LIBRARIES += libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog


# property
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_ipc_wrapper_common_server
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
LOCAL_PRELINK_MODULE := false
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
#-----------------------------------------------------------

include $(MTKCAM_SHARED_LIBRARY)





################################################################################
# libmtkcam_ipc_wrapper_common_client
################################################################################
include $(CLEAR_VARS)


MTKCAM_HAL3A_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/
MTKCAM_HAL3A_COMMON_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
MTKCAM_HAL3A_HEADER_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
MTKCAM_IPC_ROOT_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/ipc


LOCAL_C_INCLUDES += $(MTKCAM_C_INCLUDES)



#------------------- ISP Include -----------------------------------

LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-android/include/impl
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include


LOCAL_SRC_FILES += src/IPCClientShmMgr.cpp


#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DMTK_IPC_SERVER_TEST


LOCAL_HEADER_LIBRARIES +=  libcutils_headers
LOCAL_HEADER_LIBRARIES += libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libutils_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

# IPC Common
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers

# MTK IPC Client
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers

# IPC Dummy
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_dummy_headers

# IPC Facility
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_core_internal_headers mtkcam_interfaces_headers

LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

# property
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

# MTK IPC Client
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_wrapper_mtk_client

# IPC Facility
LOCAL_SHARED_LIBRARIES += libmtkcam_ipc_core
LOCAL_SHARED_LIBRARIES += libmtkcam_ca
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_WHOLE_STATIC_LIBRARIES += libmtkcam_sysutils.android

#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_ipc_wrapper_common_client
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MODULE_TAGS := optional
LOCAL_PRELINK_MODULE := false
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
#-----------------------------------------------------------

include $(MTKCAM_SHARED_LIBRARY)



include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))
