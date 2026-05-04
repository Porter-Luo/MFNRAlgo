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
# LOCAL_MODULE := libhal3a_headers
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/include/$(MTKCAM_DRV_PLATFORM)/drv
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal/aaa_hal/platform/$(MTKCAM_AAA_HAL_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/aaahal/aaa_hal/platform/$(MTKCAM_AAA_HAL_PLATFORM)/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/$(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)
# AOV AE/AWB DB Util
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libcommon_lib/lib3a.aaautil/v2_0/include
LOCAL_MODULE := libhal3a_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#-----------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# LOCAL_MODULE := libcam.hal3a
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/driver.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/aaa.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk

MTKCAM_3A_PATH        := $(MTK_PATH_SOURCE)/hardware/mtkcam/aaa/source/$(MTKCAM_AAA_PLATFORM)

$(info "========================AAA_HAL_IMP.MK=============================")
$(info "TOP=$(TOP)")
$(info "MTK_PATH_SOURCE=$(MTK_PATH_SOURCE)")
$(info "VERSION=$(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)")
$(info "MTKCAM_AAA_HAL_PLATFORM=$(MTKCAM_AAA_HAL_PLATFORM)")
$(info "========================AAA_HAL_IMP.MK=============================")
# #--------------------- Source File --------------------------------------
LOCAL_SRC_FILES += IHal3A.cpp
LOCAL_SRC_FILES += Hal3AImp_v1_0.cpp
LOCAL_SRC_FILES += Hal3AImp_v2_0.cpp
LOCAL_SRC_FILES += result_convert/ResultConvertImp.cpp
LOCAL_SRC_FILES += result_convert/platform/$(MTKCAM_AAA_HAL_PLATFORM)/ResultConvertMetaBuf.cpp
LOCAL_SRC_FILES += ThreadHelper.cpp
LOCAL_SRC_FILES += EnQInfoImp.cpp
# CCT
LOCAL_SRC_FILES += ../../../common/cct_svr/cctsvr_entry.cpp

LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
# for Stereo Feature
LOCAL_SHARED_LIBRARIES += lib3a.awbsync
LOCAL_SRC_FILES += sync3a_wrapper/Sync3AWrapper.cpp
LOCAL_SHARED_LIBRARIES += lib3a.ae
# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_flickerhal_headers libhal3a_headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers libmgr3a_adapt_headers libhal3a_utils_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers
LOCAL_HEADER_LIBRARIES += libcam_ae_v4l2_headers libcam_awb_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.lensdrv_headers libcam.hal3a.oisdrv_headers libcam.hal3a.tofdrv_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers libmtkcam_hal3a_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.afassitmgr_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcameracustom.ae.headers
LOCAL_HEADER_LIBRARIES += libcameracustom.ae_flow.headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.flicker.v4l2_headers
LOCAL_HEADER_LIBRARIES += liblscmgr_headers
# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

# Sandbox IPC
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers
LOCAL_HEADER_LIBRARIES += libcam_ipc_nvbuf_headers

# [3AHAL Customize plug-in]
LOCAL_HEADER_LIBRARIES += libmtkcam_hal3a_custom_headers

LOCAL_CFLAGS += -DMTKCAM_TINYMW_SUPPORT
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
endif
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_CFLAGS += -DMTKCAM_ISP7_IT
endif

LOCAL_CPPFLAGS += -frtti

# for SQLiteModule
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

# [3AHAL Customize plug-in]
LOCAL_CFLAGS += -DHAL3A_CUSTOM_FLOW=1

ifneq (,$(filter $(strip $(ISPHAL_MAJOR_VER)), v2 v3))
    $(info "hal3a ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) skip Werror")
else
    $(info "hal3a ISPHAL_MAJOR_VER=$(ISPHAL_MAJOR_VER) use Werror")
    #LOCAL_CFLAGS += -Werror
    LOCAL_CFLAGS += -ferror-limit=0
    LOCAL_CFLAGS += -Wno-macro-redefined
    LOCAL_CFLAGS += -Wno-c++20-extensions
endif
# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider
LOCAL_SHARED_LIBRARIES += libmgr3a.adapt
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libprocessgroup
LOCAL_STATIC_LIBRARIES += lib3a.ccu.headers
LOCAL_SHARED_LIBRARIES += lib3a.af.core
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += lib3a.awb.core
LOCAL_SHARED_LIBRARIES += lib3a.flash
LOCAL_SHARED_LIBRARIES += lib3a.ae
LOCAL_SHARED_LIBRARIES += lib3a.stat
LOCAL_SHARED_LIBRARIES += lib3a.custom.ae
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
LOCAL_SHARED_LIBRARIES += libmtkcam.atmseventmgr
LOCAL_SHARED_LIBRARIES += libcameracustom
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.awb_v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.stt_v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.ae.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flicker.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.sensor.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flash.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.tone.mgr.v4l2
LOCAL_SHARED_LIBRARIES += libcam.afmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.afassitmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.policy
LOCAL_SHARED_LIBRARIES += libcam.hal3a.3aProvider
LOCAL_SHARED_LIBRARIES += libcam.hal3a.guard
LOCAL_SHARED_LIBRARIES += libmtkcam_perfctrl
# CTM
LOCAL_SHARED_LIBRARIES += libmtkcam_taskmgr

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
endif
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
endif

# Sandbox IPC
LOCAL_SHARED_LIBRARIES += libcam_ipc_nvbuf_client

# for AOV
LOCAL_SHARED_LIBRARIES += libaaa_aaautil

# [3AHAL Customize plug-in]
LOCAL_SHARED_LIBRARIES += libcam.hal3a.custom

# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MULTILIB := first

#-----------------------------------------------------------
ifeq ($(MTK_GENERIC_HAL),yes)
LOCAL_INTERMEDIATES         := $(call intermediates-dir-for,$(LOCAL_MODULE_CLASS),$(LOCAL_MODULE).$(MTKCAM_TARGET_BOARD_PLATFORM))
else
LOCAL_INTERMEDIATES         := $(call local-intermediates-dir)
endif
LOCAL_GEN_TOOL              := $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/enum2str
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
    DB_EXT_HEADER_PATH := $(call intermediates-dir-for,ETC,ParameterDB.$(MTKCAM_TARGET_BOARD_PLATFORM))
    LOCAL_ISP_PROFILE_HEADER    := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h
endif
LOCAL_ISP_PROFILE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EIspProfile_string.h
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_ISP_PROFILE_HEADER:=$(LOCAL_ISP_PROFILE_HEADER)
$(LOCAL_ISP_PROFILE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)

$(LOCAL_ISP_PROFILE_STR_ARRAY): $(LOCAL_ISP_PROFILE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_ISP_PROFILE_HEADER) EIspProfile_ strEIspProfile > $@ || { rm $@; exit -1; }

LOCAL_GENERATED_SOURCES += $(LOCAL_ISP_PROFILE_STR_ARRAY)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_INTERMEDIATES)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_INTERMEDIATES)/..

#-----------------------------------------------------------
ifeq ($(MTK_CAM_NEW_NVRAM_SUPPORT),1)
#LOCAL_INTERMEDIATES         := $(call local-intermediates-dir)
#LOCAL_GEN_TOOL              := $(LOCAL_PATH)/enum2str
LOCAL_MODULE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EModule_string.h
LOCAL_APP_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EApp_string.h
#LOCAL_ISP_PROFILE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/EIspProfile_string.h
LOCAL_SENSOR_MODE_STR_ARRAY := $(LOCAL_INTERMEDIATES)/ESensorMode_string.h

DB_EXT_HEADER_PATH := $(call intermediates-dir-for,ETC,ParameterDB.$(MTKCAM_TARGET_BOARD_PLATFORM))
LOCAL_MODULE_HEADER    := $(DB_EXT_HEADER_PATH)/tuning_mapping/cam_idx_struct_ext.h

# set local option
$(LOCAL_MODULE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_MODULE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_APP_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_APP_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_MODULE_HEADER:=$(LOCAL_MODULE_HEADER)
$(LOCAL_SENSOR_MODE_STR_ARRAY):LOCAL_GEN_TOOL:=$(LOCAL_GEN_TOOL)

$(LOCAL_MODULE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EModule_ strEModule > $@ || { rm $@; exit -1; }
$(LOCAL_APP_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EApp_ strEApp > $@ || { rm $@; exit -1; }
#$(LOCAL_ISP_PROFILE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
#	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) EIspProfile_ strEIspProfile > $@ || { rm $@; exit -1; }
$(LOCAL_SENSOR_MODE_STR_ARRAY): $(LOCAL_MODULE_HEADER) $(LOCAL_GEN_TOOL)
	$(LOCAL_GEN_TOOL) $(LOCAL_MODULE_HEADER) ESensorMode_ strESensorMode > $@ || { rm $@; exit -1; }

LOCAL_GENERATED_SOURCES += $(LOCAL_MODULE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_APP_STR_ARRAY)
#LOCAL_GENERATED_SOURCES += $(LOCAL_ISP_PROFILE_STR_ARRAY)
LOCAL_GENERATED_SOURCES += $(LOCAL_SENSOR_MODE_STR_ARRAY)
endif

#------------- Exif Check Sum ----------------------------------------------
######################################################LOCAL_MODULE_CLASS    := SHARED_LIBRARIES
ifeq ($(MTK_GENERIC_HAL),yes)
INTERMEDIATES         := $(call intermediates-dir-for,$(LOCAL_MODULE_CLASS),$(LOCAL_MODULE).$(MTKCAM_TARGET_BOARD_PLATFORM))
else
INTERMEDIATES         := $(call local-intermediates-dir)
endif
CHKSUM                := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/utils/gen_exif_tag_chksum
CHKSUMEXE             := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/utils/AdlerCheck
MTK_AAA_EXIF_TAG_PATH := $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa
MTK_AE_EXIF_TAG_PATH  := $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
MTK_AF_EXIF_TAG_PATH  := $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libaf_v2_lib/lib3a.af.core/v2_0/include
MTK_AWB_EXIF_TAG_PATH := $(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawb_v2_lib/v2_0/include
MTK_FLASH_EXIF_TAG_PATH  := $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libflash_v2_lib/lib3a.flash/include
MTK_ISP_EXIF_TAG_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)/debug_exif

LOCAL_EXIF_CHECK_SUM := $(INTERMEDIATES)/test/aaa_exif_tag_chksum.h
# set local option
$(LOCAL_EXIF_CHECK_SUM):CHKSUM:=$(CHKSUM)
$(LOCAL_EXIF_CHECK_SUM):CHKSUMEXE:=$(CHKSUMEXE)
$(LOCAL_EXIF_CHECK_SUM):MTK_AE_EXIF_TAG_PATH:=$(MTK_AE_EXIF_TAG_PATH)
$(LOCAL_EXIF_CHECK_SUM):MTK_AF_EXIF_TAF_PATH:=$(MTK_AF_EXIF_TAG_PATH)
$(LOCAL_EXIF_CHECK_SUM):MTK_AWB_EXIF_TAG_PATH:=$(MTK_AWB_EXIF_TAG_PATH)
$(LOCAL_EXIF_CHECK_SUM):MTK_AAA_EXIF_TAG_PATH:=$(MTK_AAA_EXIF_TAG_PATH)
$(LOCAL_EXIF_CHECK_SUM):MTK_ISP_EXIF_TAG_PATH:=$(MTK_ISP_EXIF_TAG_PATH)

$(LOCAL_EXIF_CHECK_SUM): \
 $(CHKSUM) \
 $(CHKSUMEXE) \
 $(MTK_AE_EXIF_TAG_PATH)/dbg_ae_param.h \
 $(MTK_AF_EXIF_TAG_PATH)/dbg_af_param.h \
 $(MTK_AWB_EXIF_TAG_PATH)/dbg_awb_param.h \
 $(MTK_FLASH_EXIF_TAG_PATH)/dbg_flash_param.h \
 $(MTK_AAA_EXIF_TAG_PATH)/dbg_flicker_param.h \
 $(MTK_ISP_EXIF_TAG_PATH)/dbg_isp_param.h \
 $(MTK_AAA_EXIF_TAG_PATH)/dbg_shading_param.h
	echo "generate $@ from $^"
	rm -rf $@
	$(CHKSUM) $(MTK_AE_EXIF_TAG_PATH)/dbg_ae_param.h $(CHKSUMEXE)      && \
	$(CHKSUM) $(MTK_AF_EXIF_TAG_PATH)/dbg_af_param.h $(CHKSUMEXE)      && \
	$(CHKSUM) $(MTK_AWB_EXIF_TAG_PATH)/dbg_awb_param.h $(CHKSUMEXE)     && \
	$(CHKSUM) $(MTK_FLASH_EXIF_TAG_PATH)/dbg_flash_param.h $(CHKSUMEXE)   && \
	$(CHKSUM) $(MTK_AAA_EXIF_TAG_PATH)/dbg_flicker_param.h $(CHKSUMEXE) && \
	$(CHKSUM) $(MTK_ISP_EXIF_TAG_PATH)/dbg_isp_param.h $(CHKSUMEXE)     && \
	$(CHKSUM) $(MTK_AAA_EXIF_TAG_PATH)/dbg_shading_param.h $(CHKSUMEXE) || \
	{ >2 echo "generate $@ fail"; exit -1; }
	echo "#define CHKSUM_DBG_AE_PARAM      $(shell $(CHKSUM) $(MTK_AE_EXIF_TAG_PATH)/dbg_ae_param.h $(CHKSUMEXE))" >> $@
	echo "#define CHKSUM_DBG_AF_PARAM      $(shell $(CHKSUM) $(MTK_AF_EXIF_TAG_PATH)/dbg_af_param.h $(CHKSUMEXE))" >> $@
	echo "#define CHKSUM_DBG_AWB_PARAM     $(shell $(CHKSUM) $(MTK_AWB_EXIF_TAG_PATH)/dbg_awb_param.h $(CHKSUMEXE))" >> $@
	echo "#define CHKSUM_DBG_FLASH_PARAM   $(shell $(CHKSUM) $(MTK_FLASH_EXIF_TAG_PATH)/dbg_flash_param.h $(CHKSUMEXE))" >> $@
	echo "#define CHKSUM_DBG_FLICKER_PARAM $(shell $(CHKSUM) $(MTK_AAA_EXIF_TAG_PATH)/dbg_flicker_param.h $(CHKSUMEXE))" >> $@
	echo "#define CHKSUM_DBG_ISP_PARAM     $(shell $(CHKSUM) $(MTK_ISP_EXIF_TAG_PATH)/dbg_isp_param.h $(CHKSUMEXE))" >> $@
	echo "#define CHKSUM_DBG_SHADING_PARAM $(shell $(CHKSUM) $(MTK_AAA_EXIF_TAG_PATH)/dbg_shading_param.h $(CHKSUMEXE))" >> $@

LOCAL_GENERATED_SOURCES += $(LOCAL_EXIF_CHECK_SUM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(INTERMEDIATES)

#--------------------------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
include $(call all-makefiles-under,$(LOCAL_PATH))

