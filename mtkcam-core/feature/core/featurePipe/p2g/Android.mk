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
include $(CLEAR_VARS)
################################################################################
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam_option.mk
include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
LOCAL_C_INCLUDES += $(call include-path-for, camera)
LOCAL_C_INCLUDES += $(LOCAL_PATH)/include
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -Werror
################################################################################
MCNR_ALGO_READY := yes
ifeq ($(MCNR_ALGO_READY),yes)
LOCAL_CFLAGS += -DMCNR_ALGO_READY=1
else
LOCAL_CFLAGS += -DMCNR_ALGO_READY=0
endif

ifeq ($(strip $(shell expr $(MTKCAM_OPT_ISP_VER) \< 70)),1)
LOCAL_CFLAGS += -DIS_ISP6S_P2G=1
else
LOCAL_CFLAGS += -DIS_ISP6S_P2G=0
endif
################################################################################
LOCAL_SRC_FILES += common/BufferPoolCtrl.cpp
LOCAL_SRC_FILES += common/BufferCacheHelper.cpp
LOCAL_SRC_FILES += common/DomainTransform.cpp
LOCAL_SRC_FILES += common/GImg.cpp
LOCAL_SRC_FILES += common/GImgImp.cpp
LOCAL_SRC_FILES += common/GSync.cpp
LOCAL_SRC_FILES += common/SimCtrl.cpp
LOCAL_SRC_FILES += common/Pool.cpp
LOCAL_SRC_FILES += common/BPMap.cpp
LOCAL_SRC_FILES += wrapper/P2HWUtil.cpp
LOCAL_SRC_FILES += wrapper/P2SWUtil.cpp
LOCAL_SRC_FILES += wrapper/FWMVPUtil.cpp
LOCAL_SRC_FILES += wrapper/GyroUtil.cpp
LOCAL_SRC_FILES += wrapper/WMRUtil.cpp
LOCAL_SRC_FILES += wrapper/StageUtil.cpp
LOCAL_SRC_FILES += wrapper/DumpUtil.cpp
LOCAL_SRC_FILES += wrapper/ReadbackUtil.cpp
LOCAL_SRC_FILES += wrapper/ISPFrameInfoUtil.cpp
LOCAL_SRC_FILES += wrapper/ImgStreamCtrlMetaUtil.cpp
LOCAL_SRC_FILES += pathEngine/PathEngine.cpp
LOCAL_SRC_FILES += pathEngine/PathEngine_type.cpp
LOCAL_SRC_FILES += pathEngine/PathEngine_verify.cpp
LOCAL_SRC_FILES += pathEngine/PathEngine_HwSelector.cpp
LOCAL_SRC_FILES += pathEngine/PathEngine_PortSelector.cpp
LOCAL_SRC_FILES += pathEngine/mtkcam_dep/depend_type.cpp
LOCAL_SRC_FILES += pathEngine/mtkcam_dep/depend_log.cpp
LOCAL_SRC_FILES += p2gMgr/P2GMgr.cpp
LOCAL_SRC_FILES += p2gMgr/PhaseProfile.cpp
LOCAL_SRC_FILES += p2gMgr/PhaseProfile_define.cpp
LOCAL_SRC_FILES += p2gMgr/PrintQ.cpp
LOCAL_SRC_FILES += p2gMgr/RunCtrl.cpp
LOCAL_SRC_FILES += p2gMgr/RunInfo.cpp
LOCAL_SRC_FILES += p2gMgr/SensorContext.cpp
LOCAL_SRC_FILES += p2gMgr/SecPolicy.cpp
LOCAL_SRC_FILES += p2gMgr/SkipMgr.cpp
LOCAL_SRC_FILES += sys/MECli.cpp
LOCAL_SRC_FILES += sys/MECliImp.cpp
LOCAL_SRC_FILES += sys/MEProd.cpp
LOCAL_SRC_FILES += sys/MEProdImp.cpp
LOCAL_SRC_FILES += sys/SttCli.cpp
LOCAL_SRC_FILES += sys/SttCliImp.cpp
LOCAL_SRC_FILES += sys/SttProd.cpp
LOCAL_SRC_FILES += sys/SttProdImp.cpp
################################################################################
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
# LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/include
################################################################################
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
#LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/core
################################################################################
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
################################################################################
ifeq ($(MCNR_ALGO_READY),yes)
LOCAL_HEADER_LIBRARIES += libcamalgo.mcnr_headers
endif
################################################################################
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
#LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libimgsys_main
#LOCAL_SHARED_LIBRARIES += libcam.iopipe
#LOCAL_SHARED_LIBRARIES += libmtkcam_rsc
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.feature_utils
#LOCAL_SHARED_LIBRARIES += libmtkcam_exif
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
################################################################################
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
ifeq ($(MCNR_ALGO_READY),yes)
LOCAL_SHARED_LIBRARIES += libcamalgo.mcnr
endif
LOCAL_SHARED_LIBRARIES += libfeature.mcnr
LOCAL_SHARED_LIBRARIES += libfeature.fwmvp
LOCAL_SHARED_LIBRARIES += libfeature.aiseg
LOCAL_SHARED_LIBRARIES += libcamalgo.WarpMapResizer
LOCAL_SHARED_LIBRARIES += libimgsys_main
ifeq ($(TARGET_BUILD_VARIANT),userdebug)
  ifeq ($(HAVE_AEE_FEATURE),yes)
    LOCAL_CFLAGS += -DMK_P2G_USE_AEE
  endif
endif
################################################################################
# CTM
LOCAL_SHARED_LIBRARIES += libmtkcam_taskmgr
################################################################################
LOCAL_STATIC_LIBRARIES += libmtkcam.featurepipe.core
################################################################################
LOCAL_MULTILIB := first
LOCAL_MODULE := libmtkcam.featurepipe.p2g
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_SHARED_LIBRARY)
################################################################################
#
################################################################################
#include $(call all-makefiles-under,$(LOCAL_PATH))
#include $(LOCAL_PATH)/vnr_lib/Android.mk
