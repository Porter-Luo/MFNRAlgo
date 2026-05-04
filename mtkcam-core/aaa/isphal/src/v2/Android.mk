# Copyright (C) 2008 The Android Open Source Project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

################################################################################
#
################################################################################
LOCAL_PATH := $(call my-dir)

################################################################################
# libcam_halisp_imp_headers
################################################################################
include $(CLEAR_VARS)
#--------------------------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

#--------------------------------------------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/utils/TuningUtils
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/include/fw_me
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/include/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)/isp_tuning
#LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/isp/7/include

LOCAL_EXPORT_HEADER_LIBRARY_HEADERS += mtkcam_interfaces_headers

# common
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/aaa
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/inc/debug_exif/aaa
ifdef MTK_DB_PROJECT_NAME
MTK_3A_DB_PROJECT_NAME := camera_db_$(MTK_DB_PROJECT_NAME)
ALL_SUBDIR := $(notdir $(wildcard $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/*))
ifeq ($(filter $(ALL_SUBDIR), $(MTK_3A_DB_PROJECT_NAME)),)
MTK_3A_DB_PROJECT_NAME := camera_db
endif
else
MTK_3A_DB_PROJECT_NAME := camera_db
endif
$(info $(MTKCAM_TARGET_BOARD_PLATFORM) [DBFolderName] [mtkcam-core] [3A] $(MTK_3A_DB_PROJECT_NAME))
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/$(ISPHAL_CUSTOM_HAL_VER)/$(MTK_3A_DB_PROJECT_NAME)/include

# algo
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libae_v2_lib/lib3a.ae/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libawb_v2_lib/v2_0/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/liblsc_lib/libcamalgo.lsc/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/toneutil/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/crossbuild/include

# isp tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation/isp_tuning/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/$(ISPHAL_MINOR_VER)/isp_interpolation/isp_tuning/$(INTERPOLATION_FOLDER)

#--------------------------------------------------------------------------
LOCAL_MODULE := libcam_halisp_imp_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#--------------------------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# libcam_metabuffer_headers
################################################################################
include $(CLEAR_VARS)
#--------------------------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/include/private/$(MTKCAM_TARGET_BOARD_PLATFORM)
#--------------------------------------------------------------------------
LOCAL_MODULE := libcam_metabuffer_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#--------------------------------------------------------------------------
include $(MTKCAM_BUILD_HEADER_LIBRARY)

################################################################################
# libcam.halisp.imp.v4l2
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

#-----------------------------------------------------------
# hw block
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt6895)
SUPPORT_CAC := 0
SUPPORT_QuadBayer := 1
SUPPORT_XTRAW := 1
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockAKS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockC2G.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCCM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDGN.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockEE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFUS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2C.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2CX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHLR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockIGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTMS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockNDG.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTopEnable.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWB.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlockDCE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockACTS.cpp
# LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCAC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZH2N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS4N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS8T.cpp
# LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockRZH4N6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFRZ.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHPX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockQBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockQRM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockREC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNRS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCY.cpp
# LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockRZH4N6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTDSHP.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockME.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTSFS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMSYUV.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSLK.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZ8T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockURZ6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWPE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBCSYNC.cpp
endif
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt6879)
SUPPORT_CAC := 0
SUPPORT_QuadBayer := 0
SUPPORT_XTRAW := 1
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockAKS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockC2G.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCCM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDGN.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockEE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFUS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2C.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2CX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHLR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockIGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTMS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockNDG.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTopEnable.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWB.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlockDCE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockACTS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZH2N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS4N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS8T.cpp
# LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFRZ.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHPX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockREC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNRS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCY.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTDSHP.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockME.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTSFS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMSYUV.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSLK.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZ8T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockURZ6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWPE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBCSYNC.cpp
endif
ifeq ($(strip $(MTKCAM_TARGET_BOARD_PLATFORM)),mt6983)
SUPPORT_CAC := 0
SUPPORT_QuadBayer := 1
SUPPORT_XTRAW := 1
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockAKS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockC2G.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCCM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDGN.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockEE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFUS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2C.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2CX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHLR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockIGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTMS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockNDG.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTopEnable.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWB.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlockDCE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockACTS.cpp
# LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCAC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZH2N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS4N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS8T.cpp
# LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockRZH4N6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFRZ.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHPX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockQBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockQRM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockREC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNRS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCY.cpp
# LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockRZH4N6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTDSHP.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockME.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTSFS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMSYUV.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSLK.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZ8T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockURZ6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWPE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBCSYNC.cpp
endif
ifeq ($(strip $(ISP_FPGA_PLATFORM)),mt8139)
SUPPORT_CAC := 1
SUPPORT_QuadBayer := 0
SUPPORT_XTRAW := 0
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockAKS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockC2G.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCCM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDGN.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockEE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFUS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2C.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2CX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHLR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockIGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTMS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockNDG.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTopEnable.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWB.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlockDCE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockACTS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCAC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZH2N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS4N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS8T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFRZ.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHPX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockREC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNRS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCY.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTDSHP.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockME.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTSFS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMSYUV.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSLK.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZ8T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockURZ6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWPE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBCSYNC.cpp
endif
ifeq ($(strip $(ISP_FPGA_PLATFORM)),mt8195)
SUPPORT_CAC := 1
SUPPORT_QuadBayer := 1
SUPPORT_XTRAW := 0
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockAKS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockC2G.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCCM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDGN.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockEE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFUS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2C.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockG2CX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHLR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockIGGM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLSC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockLTMS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockNDG.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTopEnable.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockWB.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlock.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/SwBlockDCE.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockACTS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockCAC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZH2N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS4N.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockDRZS8T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockRZH4N6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockFRZ.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockHPX.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockQBPC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockQRM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockREC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSNRS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTCY.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockRZH4N6T.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTDSHP.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNC.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNCS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTNR.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockME.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMM.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockTSFS.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockMSYUV.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockSLK.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/ispblocks/HwBlockOBCSYNC.cpp
endif

# others
LOCAL_SRC_FILES += HalIspImpBase.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/exif/HalIspExif.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/HalIspImp.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/TuningControlFlow.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_CFLAGS += -fexceptions
LOCAL_CFLAGS += -DSUPPORT_CAC=$(SUPPORT_CAC)
LOCAL_CFLAGS += -DSUPPORT_QuadBayer=$(SUPPORT_QuadBayer)
LOCAL_CFLAGS += -DSUPPORT_XTRAW=$(SUPPORT_XTRAW)

#for user_load judgment
ifeq ($(TARGET_BUILD_VARIANT), user)
LOCAL_CFLAGS += -DIS_BUILD_USER=1
else
LOCAL_CFLAGS += -DIS_BUILD_USER=0
endif

# FPGA EP USE
ifeq ($(ISPHAL_EP_ENABLE),yes)
LOCAL_CFLAGS += -DFAKE_3A_POOL
LOCAL_CFLAGS += -DISP_HAL_MT6983
ifeq ($(strip $(ISP_FPGA_PLATFORM)),mt8139)
LOCAL_CFLAGS += -DTRAW_WO_RAW_MOD
endif
endif

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers libcam_cac_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.tuning_utils_headers
LOCAL_HEADER_LIBRARIES += libcamalgo.mcnr_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_cache_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += liblscmgr_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_topcontrol_v4l2_headers
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcutils libutils liblog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
LOCAL_SHARED_LIBRARIES += libmtkcam.atmseventmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcam.isptuning.v4l2
LOCAL_SHARED_LIBRARIES += libispfeature_mtkcam.v4l2
LOCAL_SHARED_LIBRARIES += libaaa_gma libaaa_ltmx libaaa_tnc
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL libaaa_toneutil
LOCAL_SHARED_LIBRARIES += libcamalgo.fus
LOCAL_SHARED_LIBRARIES += libcamalgo.mcnr
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.3a
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL libDBAccessor_ISP
LOCAL_SHARED_LIBRARIES += libcam.tuningcachemgr
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TopCtrlMgr
LOCAL_SHARED_LIBRARIES += libcameracustom_camera_db_ext

#algo aosp log
LOCAL_SHARED_LIBRARIES += libalgo.aosp.log

# lsc
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.lsctbl.v4l2

# stat
LOCAL_SHARED_LIBRARIES += lib3a.stat

# tuning data provider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider

#-----------------------------------------------------------
LOCAL_MODULE := libcam.halisp.imp.v4l2
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
# libcam.halisp.TuningDataProvider
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

# tuningdata provider
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/tuning/TuningDataProviderFeature.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/tuning/TuningDataProvider.cpp
LOCAL_SRC_FILES += $(ISPHAL_MINOR_VER)/tuning/ParameterHistoryHandler.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_CFLAGS += -DSUPPORT_CAC=$(SUPPORT_CAC)
LOCAL_CFLAGS += -DSUPPORT_QuadBayer=$(SUPPORT_QuadBayer)
LOCAL_CFLAGS += -DSUPPORT_XTRAW=$(SUPPORT_XTRAW)

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195))
	SUPPORT_CAC := 1
else
	SUPPORT_CAC := 0
endif
LOCAL_CFLAGS += -DSUPPORT_CAC=$(SUPPORT_CAC)

# FPGA EP USE
ifeq ($(ISPHAL_EP_ENABLE),yes)
LOCAL_CFLAGS += -DISP_HAL_MT6983
ifeq ($(strip $(ISP_FPGA_PLATFORM)),mt8139)
LOCAL_CFLAGS += -DTRAW_WO_RAW_MOD
endif
endif

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers libcam_cac_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_topcontrol_v4l2_headers
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcutils libutils liblog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_tuning_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libmtkcam_mapping_mgr
LOCAL_SHARED_LIBRARIES += libmtkcam.atmseventmgr
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.nvram.v4l2
LOCAL_SHARED_LIBRARIES += libcam.isptuning.v4l2
LOCAL_SHARED_LIBRARIES += libispfeature_mtkcam.v4l2
LOCAL_SHARED_LIBRARIES += libaaa_ltmx libaaa_tnc
LOCAL_SHARED_LIBRARIES += libcamalgo.fus
LOCAL_SHARED_LIBRARIES += libcamalgo.lsc
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.3a
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL libDBAccessor_ISP
LOCAL_SHARED_LIBRARIES += libBasicModule
LOCAL_SHARED_LIBRARIES += libcam.halisp.TopCtrlMgr
LOCAL_SHARED_LIBRARIES += libcameracustom_camera_db_ext

# lsc
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.lsctbl.v4l2

# stat
LOCAL_SHARED_LIBRARIES += lib3a.stat

#-----------------------------------------------------------
LOCAL_MODULE := libcam.halisp.TuningDataProvider
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)


################################################################################
# libcam.halisp.TuningDataProviderFactory
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

# tuningdata provider factory
LOCAL_SRC_FILES += TuningDataProviderFactory.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers libcam_cac_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libcameracustom_headers
LOCAL_HEADER_LIBRARIES += libcam.isp.custom.headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_common_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_ipc_wrapper_mtk_headers
LOCAL_HEADER_LIBRARIES += libcam_ipc_tdp_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers

#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcutils libutils liblog
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider
# temp disable ipc for tuning data provider
# LOCAL_SHARED_LIBRARIES += libcam_ipc_tdp_client

# lsc
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.lsctbl.v4l2

# stat
LOCAL_SHARED_LIBRARIES += lib3a.stat

#-----------------------------------------------------------
LOCAL_MODULE := libcam.halisp.TuningDataProviderFactory
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/isphalcfg.mk

ISPHAL_ALL_MAKEFILES := $(call all-makefiles-under, $(LOCAL_PATH))

#build makefiles under directories
ISPHAL_FILTER_STR += $(ISPHAL_MINOR_VER)

ISPHAL_BUILD_FILES := $(filter $(addsuffix /Android.mk, $(addprefix %, $(ISPHAL_FILTER_STR))), $(ISPHAL_ALL_MAKEFILES))

ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)
include $(ISPHAL_BUILD_FILES)
endif
