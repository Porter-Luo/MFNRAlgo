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
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/include/isphalimp/$(ISPHAL_MAJOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include/mtkcam-core/isphal/$(MTKCAM_TARGET_BOARD_PLATFORM)/isp_tuning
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
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_3a/libpd_lib/lib3a.af.assist/$(MTKCAM_TARGET_BOARD_PLATFORM)/include/
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/liblsc_lib/libcamalgo.lsc/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_feature/libInlineCompGyro_lib/libcamalgo.InlineCompGyro/$(MTKCAM_TARGET_BOARD_PLATFORM)/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/toneutil/include
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/libcamera_ext/crossbuild/include

# isp tuning
LOCAL_EXPORT_C_INCLUDE_DIRS += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/isp_interpolation/isp_tuning/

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
$(info "hhhhhhh MTKCAM_TARGET_BOARD_PLATFORM=$(MTKCAM_TARGET_BOARD_PLATFORM)")
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/isphal/src/$(ISPHAL_MAJOR_VER)/modulecfg_$(MTKCAM_TARGET_BOARD_PLATFORM).mk

$(info "EN_OBC_R1=$(EN_OBC_R1)")
$(info "EN_OBC_R2=$(EN_OBC_R2)")
$(info "EN_OBC_R3=$(EN_OBC_R3)")
$(info "EN_OBC_T1=$(EN_OBC_T1)")
$(info "EN_BPC_R1=$(EN_BPC_R1)")
$(info "EN_BPC_R2=$(EN_BPC_R2)")
$(info "EN_BPC_R3=$(EN_BPC_R3)")
$(info "EN_BPC_T1=$(EN_BPC_T1)")
$(info "EN_WB_R1=$(EN_WB_R1)")
$(info "EN_WB_T1=$(EN_WB_T1)")
$(info "EN_FUS_R1=$(EN_FUS_R1)")
$(info "EN_DGN_R1=$(EN_DGN_R1)")
$(info "EN_DGN_T1=$(EN_DGN_T1)")
$(info "EN_CAC_R1=$(EN_CAC_R1)")
$(info "EN_CAC_T1=$(EN_CAC_T1)")
$(info "EN_CCM_R1=$(EN_CCM_R1)")
$(info "EN_CCM_R2=$(EN_CCM_R2)")
$(info "EN_CCM_R3=$(EN_CCM_R3)")
$(info "EN_CGN_R1=$(EN_CGN_R1)")
$(info "EN_CGN_D1=$(EN_CGN_D1)")
$(info "EN_CCM_T1=$(EN_CCM_T1)")
$(info "EN_DM_R1=$(EN_DM_R1)")
$(info "EN_DM_T1=$(EN_DM_T1)")
$(info "EN_QBPC_R1=$(EN_QBPC_R1)")
$(info "EN_HDBPC_R1=$(EN_HDBPC_R1)")
$(info "EN_NBPC_R1=$(EN_NBPC_R1)")
$(info "EN_RGBWM_R1=$(EN_RGBWM_R1)")
$(info "EN_RGBWM_T1=$(EN_RGBWM_T1)")
$(info "EN_RNR_R1=$(EN_RNR_R1)")
$(info "EN_RNR_R2=$(EN_RNR_R2)")
$(info "EN_RNR_R3=$(EN_RNR_R3)")
$(info "EN_RNR_T1=$(EN_RNR_T1)")
$(info "EN_TCYS_R1=$(EN_TCYS_R1)")
$(info "EN_RGBBIN_D1=$(EN_RGBBIN_D1)")
$(info "EN_QBPC_T1=$(EN_QBPC_T1)")
$(info "EN_HDBPC_T1=$(EN_HDBPC_T1)")
$(info "EN_NBPC_T1=$(EN_NBPC_T1)")
$(info "EN_HDRM_R1=$(EN_HDRM_R1)")
$(info "EN_HDRM_T1=$(EN_HDRM_T1)")
$(info "EN_NRM_R1=$(EN_NRM_R1)")
$(info "EN_NRM_T1=$(EN_NRM_T1)")
$(info "EN_QRM_R1=$(EN_QRM_R1)")
$(info "EN_QRM_T1=$(EN_QRM_T1)")
$(info "EN_G2C_R1=$(EN_G2C_R1)")
$(info "EN_G2C_R2=$(EN_G2C_R2)")
$(info "EN_G2C_R3=$(EN_G2C_R3)")
$(info "EN_GGM_R1=$(EN_GGM_R1)")
$(info "EN_GGM_R2=$(EN_GGM_R2)")
$(info "EN_GGM_R3=$(EN_GGM_R3)")
$(info "EN_GGM_T1=$(EN_GGM_T1)")
$(info "EN_HLR_R1=$(EN_HLR_R1)")
$(info "EN_HLR_T1=$(EN_HLR_T1)")
$(info "EN_LTM_R1=$(EN_LTM_R1)")
$(info "EN_LTM_T1=$(EN_LTM_T1)")
$(info "EN_LTMS_R1=$(EN_LTMS_R1)")
$(info "EN_LTMS_T1=$(EN_LTMS_T1)")
$(info "EN_DRZH2N_R1=$(EN_DRZH2N_R1)")
$(info "EN_DRZH2N_R2=$(EN_DRZH2N_R2)")
$(info "EN_DRZH2N_R3=$(EN_DRZH2N_R3)")
$(info "EN_DRZH2N_R4=$(EN_DRZH2N_R4)")
$(info "EN_DRZH2N_R5=$(EN_DRZH2N_R5)")
$(info "EN_DRZH2N_R6=$(EN_DRZH2N_R6)")
$(info "EN_DRZH2N_R7=$(EN_DRZH2N_R7)")
$(info "EN_DRZH2N_R8=$(EN_DRZH2N_R8)")
$(info "EN_DRZH2N_R11=$(EN_DRZH2N_R11)")
$(info "EN_DRZH2N_R12=$(EN_DRZH2N_R12)")
$(info "EN_DRZH2N_D1=$(EN_DRZH2N_D1)")
$(info "EN_DRZH2N_D2=$(EN_DRZH2N_D2)")
$(info "EN_DRZH2N_T1=$(EN_DRZH2N_T1)")
$(info "EN_DRZH2N_T2=$(EN_DRZH2N_T2)")
$(info "EN_DRZH2N_T3=$(EN_DRZH2N_T3)")
$(info "EN_DRZH2N_T4=$(EN_DRZH2N_T4)")
$(info "EN_DRZH2N_T5=$(EN_DRZH2N_T5)")
$(info "EN_DRZH2N_T6=$(EN_DRZH2N_T6)")
$(info "EN_DRZH2N_T7=$(EN_DRZH2N_T7)")
$(info "EN_DRZH2N_T8=$(EN_DRZH2N_T8)")
$(info "EN_DRZH2N_T9=$(EN_DRZH2N_T9)")
$(info "EN_DRZS4N_R1=$(EN_DRZS4N_R1)")
$(info "EN_DRZS4N_R2=$(EN_DRZS4N_R2)")
$(info "EN_DRZS4N_R3=$(EN_DRZS4N_R3)")
$(info "EN_DRZS4N_T1=$(EN_DRZS4N_T1)")
$(info "EN_DRZS8T_R1=$(EN_DRZS8T_R1)")
$(info "EN_DRZS8T_R2=$(EN_DRZS8T_R2)")
$(info "EN_DRZS8T_T1=$(EN_DRZS8T_T1)")
$(info "EN_DRZS8T_D1=$(EN_DRZS8T_D1)")
$(info "EN_TCY_R1=$(EN_TCY_R1)")
$(info "EN_TCY_R2=$(EN_TCY_R2)")
$(info "EN_TCY_T1=$(EN_TCY_T1)")
$(info "EN_TCY_T2=$(EN_TCY_T2)")
$(info "EN_TCY_T5=$(EN_TCY_T5)")
$(info "EN_TCY_D1=$(EN_TCY_D1)")
$(info "EN_TNCS_T1=$(EN_TNCS_T1)")
$(info "EN_SLK_R1=$(EN_SLK_R1)")
$(info "EN_SLK_D1=$(EN_SLK_D1)")
$(info "EN_SLK_T1=$(EN_SLK_T1)")
$(info "EN_LSC_R1=$(EN_LSC_R1)")
$(info "EN_LSC_T1=$(EN_LSC_T1)")
$(info "EN_C2G_T1=$(EN_C2G_T1)")
$(info "EN_G2C_T1=$(EN_G2C_T1)")
$(info "EN_IGGM_T1=$(EN_IGGM_T1)")
$(info "EN_AKS_D1=$(EN_AKS_D1)")
$(info "EN_EE_D1=$(EN_EE_D1)")
$(info "EN_TNC_D1=$(EN_TNC_D1)")
$(info "EN_NDG_D1=$(EN_NDG_D1)")
$(info "EN_NDG_D2=$(EN_NDG_D2)")
$(info "EN_NDG_D3=$(EN_NDG_D3)")
$(info "EN_HPX_D1=$(EN_HPX_D1)")
$(info "EN_HPX_D2=$(EN_HPX_D2)")
$(info "EN_TNR_D1=$(EN_TNR_D1)")
$(info "EN_REC_D1=$(EN_REC_D1)")
$(info "EN_SNR_D1=$(EN_SNR_D1)")
$(info "EN_SNRS_D1=$(EN_SNRS_D1)")
$(info "EN_CNR_D1=$(EN_CNR_D1)")
$(info "EN_CSMCS_D1=$(EN_CSMCS_D1)")
$(info "EN_CSMC_D1=$(EN_CSMC_D1)")
$(info "EN_DRZ8T_P1A=$(EN_DRZ8T_P1A)")
$(info "EN_DRZ8T_P1B=$(EN_DRZ8T_P1B)")
$(info "EN_DRZF2N_T1=$(EN_DRZF2N_T1)")
$(info "EN_URZ6T_P1A=$(EN_URZ6T_P1A)")
$(info "EN_URZ6T_P1B=$(EN_URZ6T_P1B)")
$(info "EN_TCC_P1A=$(EN_TCC_P1A)")
$(info "EN_TCC_P1B=$(EN_TCC_P1B)")
$(info "EN_TDSHP_P1A=$(EN_TDSHP_P1A)")
$(info "EN_TDSHP_P1B=$(EN_TDSHP_P1B)")
$(info "EN_SLK_P1=$(EN_SLK_P1)")
$(info "EN_MM_E1=$(EN_MM_E1)")
$(info "EN_ME_E1=$(EN_ME_E1)")
$(info "EN_DEFAULT_FORCE_GMM=$(EN_DEFAULT_FORCE_GMM)")
$(info "EN_SLK_E1=$(EN_SLK_E1)")
$(info "EN_RGBBIN_T1=$(EN_RGBBIN_T1)")
$(info "EN_WPE_E1A=$(EN_WPE_E1A)")
$(info "EN_WPE_E1B=$(EN_WPE_E1B)")
$(info "EN_WPE_E1C=$(EN_WPE_E1C)")
$(info "EN_DFE_T1=$(EN_DFE_T1)")
$(info "EN_FM_D1=$(EN_FM_D1)")
$(info "EN_CBN_R1=$(EN_CBN_R1)")
$(info "EN_FBW_T1=$(EN_FBW_T1)")
$(info "EN_QMLS_R1=$(EN_QMLS_R1)")
$(info "EN_QMLS_T1=$(EN_QMLS_T1)")
$(info "EN_HDQMLS_R1=$(EN_HDQMLS_R1)")
$(info "EN_HDQMLS_T1=$(EN_HDQMLS_T1)")

$(info "EN_BPC_R1W=$(EN_BPC_R1W)")
$(info "EN_BPC_R2W=$(EN_BPC_R2W)")
$(info "EN_BPC_R3W=$(EN_BPC_R3W)")
$(info "EN_CCM_R3W=$(EN_CCM_R3W)")
$(info "EN_DM_R1W=$(EN_DM_R1W)")
$(info "EN_FUS_R1W=$(EN_FUS_R1W)")
$(info "EN_HLR_R1W=$(EN_HLR_R1W)")
$(info "EN_RNR_R1W=$(EN_RNR_R1W)")
$(info "EN_RNR_R2W=$(EN_RNR_R2W)")
$(info "EN_RNR_R3W=$(EN_RNR_R3W)")
$(info "EN_LSC_R1W=$(EN_LSC_R1W)")
$(info "EN_LTM_R1W=$(EN_LTM_R1W)")
$(info "EN_LTMS_R1W=$(EN_LTMS_R1W)")
$(info "EN_OBC_R1W=$(EN_OBC_R1W)")
$(info "EN_OBC_R2W=$(EN_OBC_R2W)")
$(info "EN_OBC_R3W=$(EN_OBC_R3W)")
$(info "EN_TCYS_R1W=$(EN_TCYS_R1W)")
$(info "EN_DGN_R1W=$(EN_DGN_R1W)")

$(info "EN_TONE_GAIN=$(EN_TONE_GAIN)")

LOCAL_SRC_FILES += ispblocks/HwBlock.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockAKS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockBPC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockC2G.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockCCM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockCNR.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockBOK.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDVGF.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDVS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDVP.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockCSMC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockCSMCS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDGN.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockEE.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockFUS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockG2C.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockGGM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockHLR.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockIGGM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockLSC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockLTM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockLTMS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockNDG.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockOBC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTopEnable.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockWB.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockCAC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDRZS4N.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDRZS8T.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockHPX.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockQBPC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockHDBPC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockNBPC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockHDRM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockNRM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockQRM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockREC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockSNR.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockSNRS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTCY.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockCGN.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTDSHP.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTNC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTNCS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTCYS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTNR.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockME.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockMM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockMSYUV.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockSLK.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockTCC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDRZ8T.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockURZ6T.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockWPE.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockCBN.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockOBCSYNC.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockRNR.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockRGBWM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDRZH2N.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDRZF2N.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockDFE.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockFM.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockFBW.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockQMLS.cpp
LOCAL_SRC_FILES += ispblocks/HwBlockHDQMLS.cpp
LOCAL_SRC_FILES += ispblocks/SwBlockFace.cpp
LOCAL_SRC_FILES += ispblocks/SwBlockToneGain.cpp
LOCAL_SRC_FILES += ispblocks/SwBlockQueryIdx.cpp
LOCAL_SRC_FILES += ispblocks/TsfTemporalSmooth.cpp

# others
LOCAL_SRC_FILES += HalIspImpBase.cpp
LOCAL_SRC_FILES += exif/HalIspExif.cpp
LOCAL_SRC_FILES += HalIspImp.cpp
LOCAL_SRC_FILES += TuningControlFlow.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_CFLAGS += -fexceptions
LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
LOCAL_CFLAGS += -Wno-macro-redefined

LOCAL_CFLAGS += -DEN_OBC_R1=$(EN_OBC_R1)
LOCAL_CFLAGS += -DEN_OBC_R2=$(EN_OBC_R2)
LOCAL_CFLAGS += -DEN_OBC_R3=$(EN_OBC_R3)
LOCAL_CFLAGS += -DEN_OBC_T1=$(EN_OBC_T1)
LOCAL_CFLAGS += -DEN_BPC_R1=$(EN_BPC_R1)
LOCAL_CFLAGS += -DEN_BPC_R2=$(EN_BPC_R2)
LOCAL_CFLAGS += -DEN_BPC_R3=$(EN_BPC_R3)
LOCAL_CFLAGS += -DEN_BPC_T1=$(EN_BPC_T1)
LOCAL_CFLAGS += -DEN_WB_R1=$(EN_WB_R1)
LOCAL_CFLAGS += -DEN_WB_T1=$(EN_WB_T1)
LOCAL_CFLAGS += -DEN_FUS_R1=$(EN_FUS_R1)
LOCAL_CFLAGS += -DEN_DGN_R1=$(EN_DGN_R1)
LOCAL_CFLAGS += -DEN_DGN_T1=$(EN_DGN_T1)
LOCAL_CFLAGS += -DEN_CAC_R1=$(EN_CAC_R1)
LOCAL_CFLAGS += -DEN_CAC_T1=$(EN_CAC_T1)
LOCAL_CFLAGS += -DEN_CCM_R1=$(EN_CCM_R1)
LOCAL_CFLAGS += -DEN_CCM_R2=$(EN_CCM_R2)
LOCAL_CFLAGS += -DEN_CCM_R3=$(EN_CCM_R3)
LOCAL_CFLAGS += -DEN_CGN_R1=$(EN_CGN_R1)
LOCAL_CFLAGS += -DEN_CGN_D1=$(EN_CGN_D1)
LOCAL_CFLAGS += -DEN_CCM_T1=$(EN_CCM_T1)
LOCAL_CFLAGS += -DEN_DM_R1=$(EN_DM_R1)
LOCAL_CFLAGS += -DEN_DM_T1=$(EN_DM_T1)
LOCAL_CFLAGS += -DEN_QBPC_R1=$(EN_QBPC_R1)
LOCAL_CFLAGS += -DEN_QBPC_GNL=$(EN_QBPC_GNL)
LOCAL_CFLAGS += -DEN_HDBPC_R1=$(EN_HDBPC_R1)
LOCAL_CFLAGS += -DEN_NBPC_R1=$(EN_NBPC_R1)
LOCAL_CFLAGS += -DEN_RGBWM_R1=$(EN_RGBWM_R1)
LOCAL_CFLAGS += -DEN_RGBWM_T1=$(EN_RGBWM_T1)
LOCAL_CFLAGS += -DEN_RNR_R1=$(EN_RNR_R1)
LOCAL_CFLAGS += -DEN_RNR_R2=$(EN_RNR_R2)
LOCAL_CFLAGS += -DEN_RNR_R3=$(EN_RNR_R3)
LOCAL_CFLAGS += -DEN_RNR_T1=$(EN_RNR_T1)
LOCAL_CFLAGS += -DEN_TCYS_R1=$(EN_TCYS_R1)
LOCAL_CFLAGS += -DEN_RGBBIN_D1=$(EN_RGBBIN_D1)
LOCAL_CFLAGS += -DEN_QBPC_T1=$(EN_QBPC_T1)
LOCAL_CFLAGS += -DEN_HDBPC_T1=$(EN_HDBPC_T1)
LOCAL_CFLAGS += -DEN_NBPC_T1=$(EN_NBPC_T1)
LOCAL_CFLAGS += -DEN_HDRM_R1=$(EN_HDRM_R1)
LOCAL_CFLAGS += -DEN_HDRM_T1=$(EN_HDRM_T1)
LOCAL_CFLAGS += -DEN_NRM_R1=$(EN_NRM_R1)
LOCAL_CFLAGS += -DEN_NRM_T1=$(EN_NRM_T1)
LOCAL_CFLAGS += -DEN_QRM_R1=$(EN_QRM_R1)
LOCAL_CFLAGS += -DEN_QRM_T1=$(EN_QRM_T1)
LOCAL_CFLAGS += -DEN_G2C_R1=$(EN_G2C_R1)
LOCAL_CFLAGS += -DEN_G2C_R2=$(EN_G2C_R2)
LOCAL_CFLAGS += -DEN_G2C_R3=$(EN_G2C_R3)
LOCAL_CFLAGS += -DEN_GGM_R1=$(EN_GGM_R1)
LOCAL_CFLAGS += -DEN_GGM_R2=$(EN_GGM_R2)
LOCAL_CFLAGS += -DEN_GGM_R3=$(EN_GGM_R3)
LOCAL_CFLAGS += -DEN_GGM_T1=$(EN_GGM_T1)
LOCAL_CFLAGS += -DEN_HLR_R1=$(EN_HLR_R1)
LOCAL_CFLAGS += -DEN_HLR_T1=$(EN_HLR_T1)
LOCAL_CFLAGS += -DEN_LTM_R1=$(EN_LTM_R1)
LOCAL_CFLAGS += -DEN_LTM_T1=$(EN_LTM_T1)
LOCAL_CFLAGS += -DEN_LTMS_R1=$(EN_LTMS_R1)
LOCAL_CFLAGS += -DEN_LTMS_T1=$(EN_LTMS_T1)
LOCAL_CFLAGS += -DEN_DRZH2N_R1=$(EN_DRZH2N_R1)
LOCAL_CFLAGS += -DEN_DRZH2N_R2=$(EN_DRZH2N_R2)
LOCAL_CFLAGS += -DEN_DRZH2N_R3=$(EN_DRZH2N_R3)
LOCAL_CFLAGS += -DEN_DRZH2N_R4=$(EN_DRZH2N_R4)
LOCAL_CFLAGS += -DEN_DRZH2N_R5=$(EN_DRZH2N_R5)
LOCAL_CFLAGS += -DEN_DRZH2N_R6=$(EN_DRZH2N_R6)
LOCAL_CFLAGS += -DEN_DRZH2N_R7=$(EN_DRZH2N_R7)
LOCAL_CFLAGS += -DEN_DRZH2N_R8=$(EN_DRZH2N_R8)
LOCAL_CFLAGS += -DEN_DRZH2N_R11=$(EN_DRZH2N_R11)
LOCAL_CFLAGS += -DEN_DRZH2N_R12=$(EN_DRZH2N_R12)
LOCAL_CFLAGS += -DEN_DRZH2N_D1=$(EN_DRZH2N_D1)
LOCAL_CFLAGS += -DEN_DRZH2N_D2=$(EN_DRZH2N_D2)
LOCAL_CFLAGS += -DEN_DRZH2N_T1=$(EN_DRZH2N_T1)
LOCAL_CFLAGS += -DEN_DRZH2N_T2=$(EN_DRZH2N_T2)
LOCAL_CFLAGS += -DEN_DRZH2N_T3=$(EN_DRZH2N_T3)
LOCAL_CFLAGS += -DEN_DRZH2N_T4=$(EN_DRZH2N_T4)
LOCAL_CFLAGS += -DEN_DRZH2N_T5=$(EN_DRZH2N_T5)
LOCAL_CFLAGS += -DEN_DRZH2N_T6=$(EN_DRZH2N_T6)
LOCAL_CFLAGS += -DEN_DRZH2N_T7=$(EN_DRZH2N_T7)
LOCAL_CFLAGS += -DEN_DRZH2N_T8=$(EN_DRZH2N_T8)
LOCAL_CFLAGS += -DEN_DRZH2N_T9=$(EN_DRZH2N_T9)
LOCAL_CFLAGS += -DEN_DRZS4N_R1=$(EN_DRZS4N_R1)
LOCAL_CFLAGS += -DEN_DRZS4N_R2=$(EN_DRZS4N_R2)
LOCAL_CFLAGS += -DEN_DRZS4N_R3=$(EN_DRZS4N_R3)
LOCAL_CFLAGS += -DEN_DRZS4N_T1=$(EN_DRZS4N_T1)
LOCAL_CFLAGS += -DEN_DRZS8T_R1=$(EN_DRZS8T_R1)
LOCAL_CFLAGS += -DEN_DRZS8T_R2=$(EN_DRZS8T_R2)
LOCAL_CFLAGS += -DEN_DRZS8T_T1=$(EN_DRZS8T_T1)
LOCAL_CFLAGS += -DEN_DRZS8T_D1=$(EN_DRZS8T_D1)
LOCAL_CFLAGS += -DEN_TCY_R1=$(EN_TCY_R1)
LOCAL_CFLAGS += -DEN_TCY_R2=$(EN_TCY_R2)
LOCAL_CFLAGS += -DEN_TCY_T1=$(EN_TCY_T1)
LOCAL_CFLAGS += -DEN_TCY_T2=$(EN_TCY_T2)
LOCAL_CFLAGS += -DEN_TCY_T5=$(EN_TCY_T5)
LOCAL_CFLAGS += -DEN_TCY_D1=$(EN_TCY_D1)
LOCAL_CFLAGS += -DEN_TNCS_T1=$(EN_TNCS_T1)
LOCAL_CFLAGS += -DEN_SLK_R1=$(EN_SLK_R1)
LOCAL_CFLAGS += -DEN_SLK_D1=$(EN_SLK_D1)
LOCAL_CFLAGS += -DEN_SLK_T1=$(EN_SLK_T1)
LOCAL_CFLAGS += -DEN_LSC_R1=$(EN_LSC_R1)
LOCAL_CFLAGS += -DEN_LSC_T1=$(EN_LSC_T1)
LOCAL_CFLAGS += -DEN_C2G_T1=$(EN_C2G_T1)
LOCAL_CFLAGS += -DEN_G2C_T1=$(EN_G2C_T1)
LOCAL_CFLAGS += -DEN_IGGM_T1=$(EN_IGGM_T1)
LOCAL_CFLAGS += -DEN_AKS_D1=$(EN_AKS_D1)
LOCAL_CFLAGS += -DEN_EE_D1=$(EN_EE_D1)
LOCAL_CFLAGS += -DEN_TNC_D1=$(EN_TNC_D1)
LOCAL_CFLAGS += -DEN_NDG_D1=$(EN_NDG_D1)
LOCAL_CFLAGS += -DEN_NDG_D2=$(EN_NDG_D2)
LOCAL_CFLAGS += -DEN_NDG_D3=$(EN_NDG_D3)
LOCAL_CFLAGS += -DEN_NDG_T1=$(EN_NDG_T1)
LOCAL_CFLAGS += -DEN_NDG_R1=$(EN_NDG_R1)
LOCAL_CFLAGS += -DEN_HPX_D1=$(EN_HPX_D1)
LOCAL_CFLAGS += -DEN_HPX_D2=$(EN_HPX_D2)
LOCAL_CFLAGS += -DEN_TNR_D1=$(EN_TNR_D1)
LOCAL_CFLAGS += -DEN_REC_D1=$(EN_REC_D1)
LOCAL_CFLAGS += -DEN_SNR_D1=$(EN_SNR_D1)
LOCAL_CFLAGS += -DEN_SNRS_D1=$(EN_SNRS_D1)
LOCAL_CFLAGS += -DEN_CNR_D1=$(EN_CNR_D1)
LOCAL_CFLAGS += -DEN_BOK_D1=$(EN_BOK_D1)
LOCAL_CFLAGS += -DEN_DVGF_E1=$(EN_DVGF_E1)
LOCAL_CFLAGS += -DEN_DVP_E1=$(EN_DVP_E1)
LOCAL_CFLAGS += -DEN_DVS_E1=$(EN_DVS_E1)
LOCAL_CFLAGS += -DEN_CSMCS_D1=$(EN_CSMCS_D1)
LOCAL_CFLAGS += -DEN_CSMC_D1=$(EN_CSMC_D1)
LOCAL_CFLAGS += -DEN_DRZ8T_P1A=$(EN_DRZ8T_P1A)
LOCAL_CFLAGS += -DEN_DRZ8T_P1B=$(EN_DRZ8T_P1B)
LOCAL_CFLAGS += -DEN_DRZF2N_T1=$(EN_DRZF2N_T1)
LOCAL_CFLAGS += -DEN_URZ6T_P1A=$(EN_URZ6T_P1A)
LOCAL_CFLAGS += -DEN_URZ6T_P1B=$(EN_URZ6T_P1B)
LOCAL_CFLAGS += -DEN_TCC_P1A=$(EN_TCC_P1A)
LOCAL_CFLAGS += -DEN_TCC_P1B=$(EN_TCC_P1B)
LOCAL_CFLAGS += -DEN_TDSHP_P1A=$(EN_TDSHP_P1A)
LOCAL_CFLAGS += -DEN_TDSHP_P1B=$(EN_TDSHP_P1B)
LOCAL_CFLAGS += -DEN_SLK_P1=$(EN_SLK_P1)
LOCAL_CFLAGS += -DEN_MM_E1=$(EN_MM_E1)
LOCAL_CFLAGS += -DEN_MM_GYRO_IS_ZOOMING=$(EN_MM_GYRO_IS_ZOOMING)
LOCAL_CFLAGS += -DEN_ME_E1=$(EN_ME_E1)
LOCAL_CFLAGS += -DEN_DEFAULT_FORCE_GMM=$(EN_DEFAULT_FORCE_GMM)
LOCAL_CFLAGS += -DEN_SLK_E1=$(EN_SLK_E1)
LOCAL_CFLAGS += -DEN_RGBBIN_T1=$(EN_RGBBIN_T1)
LOCAL_CFLAGS += -DEN_WPE_E1A=$(EN_WPE_E1A)
LOCAL_CFLAGS += -DEN_WPE_E1B=$(EN_WPE_E1B)
LOCAL_CFLAGS += -DEN_WPE_E1C=$(EN_WPE_E1C)
LOCAL_CFLAGS += -DEN_DFE_T1=$(EN_DFE_T1)
LOCAL_CFLAGS += -DEN_FM_D1=$(EN_FM_D1)
LOCAL_CFLAGS += -DEN_CBN_R1=$(EN_CBN_R1)
LOCAL_CFLAGS += -DEN_FBW_T1=$(EN_FBW_T1)
LOCAL_CFLAGS += -DEN_QMLS_R1=$(EN_QMLS_R1)
LOCAL_CFLAGS += -DEN_QMLS_T1=$(EN_QMLS_T1)
LOCAL_CFLAGS += -DEN_HDQMLS_R1=$(EN_HDQMLS_R1)
LOCAL_CFLAGS += -DEN_HDQMLS_T1=$(EN_HDQMLS_T1)

#RGBW Module
LOCAL_CFLAGS += -DEN_BPC_R1W=$(EN_BPC_R1W)
LOCAL_CFLAGS += -DEN_BPC_R2W=$(EN_BPC_R2W)
LOCAL_CFLAGS += -DEN_BPC_R3W=$(EN_BPC_R3W)
LOCAL_CFLAGS += -DEN_CCM_R3W=$(EN_CCM_R3W)
LOCAL_CFLAGS += -DEN_DM_R1W=$(EN_DM_R1W)
LOCAL_CFLAGS += -DEN_FUS_R1W=$(EN_FUS_R1W)
LOCAL_CFLAGS += -DEN_DGN_R1W=$(EN_DGN_R1W)
LOCAL_CFLAGS += -DEN_HLR_R1W=$(EN_HLR_R1W)
LOCAL_CFLAGS += -DEN_RNR_R1W=$(EN_RNR_R1W)
LOCAL_CFLAGS += -DEN_RNR_R2W=$(EN_RNR_R2W)
LOCAL_CFLAGS += -DEN_RNR_R3W=$(EN_RNR_R3W)
LOCAL_CFLAGS += -DEN_LSC_R1W=$(EN_LSC_R1W)
LOCAL_CFLAGS += -DEN_LTM_R1W=$(EN_LTM_R1W)
LOCAL_CFLAGS += -DEN_LTMS_R1W=$(EN_LTMS_R1W)
LOCAL_CFLAGS += -DEN_OBC_R1W=$(EN_OBC_R1W)
LOCAL_CFLAGS += -DEN_OBC_R2W=$(EN_OBC_R2W)
LOCAL_CFLAGS += -DEN_OBC_R3W=$(EN_OBC_R3W)
LOCAL_CFLAGS += -DEN_TCYS_R1W=$(EN_TCYS_R1W)
LOCAL_CFLAGS += -DEN_SLK_R1W=$(EN_SLK_R1W)
LOCAL_CFLAGS += -DEN_NDG_R1W=$(EN_NDG_R1W)
LOCAL_CFLAGS += -DEN_FWMM=$(EN_FWMM)

#SW BLOCK
LOCAL_CFLAGS += -DEN_TONE_GAIN=$(EN_TONE_GAIN)

ifneq ($(filter 1, $(EN_SNR_D1) $(EN_SNRS_D1) $(EN_CNR_D1) $(EN_EE_D1)),)
LOCAL_CFLAGS += -DEN_MSYUV=1
else
LOCAL_CFLAGS += -DEN_MSYUV=0
endif
ifneq ($(filter 1, $(EN_OBC_R1) $(EN_OBC_R2) $(EN_OBC_R3)),)
LOCAL_CFLAGS += -DEN_OBCSYNC=1
else
LOCAL_CFLAGS += -DEN_OBCSYNC=0
endif
ifneq ($(filter 1, $(EN_OBC_R1W) $(EN_OBC_R2W) $(EN_OBC_R3W)),)
LOCAL_CFLAGS += -DEN_OBCSYNCW=1
else
LOCAL_CFLAGS += -DEN_OBCSYNCW=0
endif

LOCAL_CFLAGS += -DEN_CONTENT_SMART_INPUT=$(EN_CONTENT_SMART_INPUT)
LOCAL_CFLAGS += -DEN_MEDIAN_FILTER_INPUT=$(EN_MEDIAN_FILTER_INPUT)
LOCAL_CFLAGS += -DEN_DM_LIGHTWEIGHT=$(EN_DM_LIGHTWEIGHT)
LOCAL_CFLAGS += -DEN_ME_TNR_TIE=$(EN_ME_TNR_TIE)

#for user_load judgment
ifeq ($(TARGET_BUILD_VARIANT), user)
LOCAL_CFLAGS += -DIS_BUILD_USER=1
else
LOCAL_CFLAGS += -DIS_BUILD_USER=0
endif

# FPGA EP USE
ifeq ($(ISPHAL_EP_ENABLE),yes)
LOCAL_CFLAGS += -DFAKE_3A_POOL
endif

LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers

LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libmtkcam.tuning_utils_headers
LOCAL_HEADER_LIBRARIES += libcamalgo.mcnr_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_cache_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += liblscmgr_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_topcontrol_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_swtopcontrol_v4l2_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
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
LOCAL_SHARED_LIBRARIES += libcamalgo.c3d
LOCAL_SHARED_LIBRARIES += libcamalgo.mcnr
LOCAL_SHARED_LIBRARIES += libcamalgo.fdft
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.3a
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL libDBAccessor_ISP
LOCAL_SHARED_LIBRARIES += libcam.tuningcachemgr
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TopCtrlMgr
LOCAL_SHARED_LIBRARIES += libcam.halisp.SwTopCtrlMgr
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libcameracustom_camera_db_ext
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
LOCAL_STATIC_LIBRARIES += libcam.hal3a_utils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.lscMgrApi
LOCAL_SHARED_LIBRARIES += libcamalgo.tsfs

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
LOCAL_SRC_FILES += tuning/TuningDataProviderFeature.cpp
LOCAL_SRC_FILES += tuning/TuningDataProvider.cpp
LOCAL_SRC_FILES += tuning/ParameterHistoryHandler.cpp
LOCAL_SRC_FILES += tuning/TuningDBHandler.cpp

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1
LOCAL_CFLAGS += -D$(ISPHAL_PLATFORM)
LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
#for user_load judgment
ifeq ($(TARGET_BUILD_VARIANT), user)
LOCAL_CFLAGS += -DIS_BUILD_USER=1
else
LOCAL_CFLAGS += -DIS_BUILD_USER=0
endif

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam.isp_mgr_helper.headers
LOCAL_HEADER_LIBRARIES += custom_common_atms_eventmgr_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_topcontrol_v4l2_headers
LOCAL_HEADER_LIBRARIES += libcam_tuning_swtopcontrol_v4l2_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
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
LOCAL_SHARED_LIBRARIES += libcamalgo.c3d
LOCAL_SHARED_LIBRARIES += libcamalgo.lsc
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.3a
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.isp
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL libDBAccessor_ISP
LOCAL_SHARED_LIBRARIES += libBasicModule
LOCAL_SHARED_LIBRARIES += libcam.halisp.TopCtrlMgr
LOCAL_SHARED_LIBRARIES += libcam.halisp.SwTopCtrlMgr
LOCAL_SHARED_LIBRARIES += libcam.halsensor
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
LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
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

ISPHAL_FILTER_STR += \
    isp_interpolation \
    isp_mgr_helper \
    plugin

ISPHAL_BUILD_FILES := $(filter $(addsuffix /Android.mk, $(addprefix %, $(ISPHAL_FILTER_STR))), $(ISPHAL_ALL_MAKEFILES))

ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)
include $(ISPHAL_BUILD_FILES)
endif
