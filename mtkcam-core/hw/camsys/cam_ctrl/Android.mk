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
LOCAL_SRC_FILES += CamCtrl.cpp
LOCAL_SRC_FILES += CamFlow/CamAssist.cpp
LOCAL_SRC_FILES += CamFlow/CamOperation.cpp
LOCAL_SRC_FILES += CamFlow/CamProcess.cpp
LOCAL_SRC_FILES += CamFlow/CamResponse.cpp
LOCAL_SRC_FILES += DataContext/ExecutionContext.cpp
LOCAL_SRC_FILES += DataContext/PipeData.cpp
LOCAL_SRC_FILES += DataContext/StreamJob.cpp
LOCAL_SRC_FILES += EquipUtility/EventLoop.cpp
LOCAL_SRC_FILES += EquipUtility/ScopeLogger.cpp
LOCAL_SRC_FILES += EquipUtility/StorageBuffer.cpp
LOCAL_SRC_FILES += EquipUtility/Utilities.cpp
LOCAL_SRC_FILES += HandleModule/Handle_Settle.cpp
LOCAL_SRC_FILES += HandleModule/HandleAaa.cpp
LOCAL_SRC_FILES += HandleModule/HandleIsp.cpp
LOCAL_SRC_FILES += HandleModule/HandlePipeDrv.cpp
LOCAL_SRC_FILES += HandleModule/HandleReqReg.cpp
LOCAL_SRC_FILES += HandleModule/HandleAiseg.cpp


#-----------------------------------------------------------
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_C_INCLUDES += $(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include

ifneq ($(MTK_BASIC_PACKAGE),yes)
LOCAL_C_INCLUDES += $(EFFECTHAL_C_INCLUDE)
endif


#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#
ifeq ($(HAVE_AEE_FEATURE),yes)
LOCAL_CFLAGS += -DHWNODE_HAVE_AEE_FEATURE=1
else
LOCAL_CFLAGS += -DHWNODE_HAVE_AEE_FEATURE=0
endif

#-----------------------------------------------------------
#LOCAL_STATIC_LIBRARIES +=

#-----------------------------------------------------------
#LOCAL_WHOLE_STATIC_LIBRARIES +=

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam_dma_map
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
#
# [AAA-ISP]
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcam.peripheralcontroller
#
# [HW/CAMSYS]
LOCAL_SHARED_LIBRARIES += libmtkcam_pipemgr
LOCAL_SHARED_LIBRARIES += libmtkcam_request_requlator
LOCAL_SHARED_LIBRARIES += libmtkcam_camcoordinator
LOCAL_SHARED_LIBRARIES += libmtkcam_camdeliver
#
# [Senosor]
LOCAL_SHARED_LIBRARIES += libcam.halsensor

LOCAL_SHARED_LIBRARIES += libmtkcam_externalisploader

LOCAL_SHARED_LIBRARIES += libfeature.aiseg
# Zoom Settings Override
LOCAL_SHARED_LIBRARIES += libcam.zoomoverridemgr

# C2PS
LOCAL_SHARED_LIBRARIES += libmtkcam_c2psperfctrl
#
# CTM
LOCAL_SHARED_LIBRARIES += libmtkcam_taskmgr

#--------------------header library-------------------------
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
# Zoom Settings Override
LOCAL_HEADER_LIBRARIES += libcam.zoomoverridemgr

#-----------------------------------------------------------
# camctrl Log Level (for compile-time loglevel control)
ifndef MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT
ifeq ($(TARGET_BUILD_VARIANT),user)
    MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT   := 2
else ifeq ($(TARGET_BUILD_VARIANT),userdebug)
    MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT   := 3
else
    MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT   := 4
endif
endif
LOCAL_CFLAGS += -DMTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT=$(MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT)
#-----------------------------------------------------------
#-----------------------------------------------------------
LOCAL_MODULE := libmtkcam_camctrl
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#LOCAL_MULTILIB := 64
LOCAL_MULTILIB := first

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)


################################################################################
#
################################################################################
include $(call all-makefiles-under,$(LOCAL_PATH))

