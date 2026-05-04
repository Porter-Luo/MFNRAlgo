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
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

ISPHAL_PLATFORM  = ISP_HAL_$(call to-upper,$(MTKCAM_TARGET_BOARD_PLATFORM))
ISPHAL_SPEED_UP_LAUNCH := no

$(info isphalcfg ISPHAL_PLATFORM=$(ISPHAL_PLATFORM), ISPHAL_PERFORMANCE_PREFER=$(ISPHAL_PERFORMANCE_PREFER))

$(info "ISP_FPGA_EP_EN=$(ISP_FPGA_EP_EN) ISP_FPGA_PLATFORM=$(ISP_FPGA_PLATFORM)")
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6879 mt6895 mt6983))
    ISPHAL_MAJOR_VER  := v2
    ISPHAL_MINOR_VER  := 0
    INTERPOLATION_FOLDER := isp71
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6886 mt6985))
    ISPHAL_MAJOR_VER  := v3
    ISPHAL_MINOR_VER  := 0
    INTERPOLATION_FOLDER := $(ISPHAL_MINOR_VER)
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6897 mt6989 mt6878))
    ISPHAL_MAJOR_VER  := v4
    ISPHAL_MINOR_VER  := 0
    INTERPOLATION_FOLDER := $(ISPHAL_MINOR_VER)
else
    ISPHAL_MAJOR_VER  := v2
    ISPHAL_MINOR_VER  := 0
    INTERPOLATION_FOLDER := isp71
endif

#default path
# MTKCAM_PATH_CUSTOM_PLATFORM := vendor/mediatek/proprietary/custom/$(MTKCAM_PLATFORM_DIR)
#MTKCAM_PATH_CUSTOM_PLATFORM := $(MTKCAM_PATH_CUSTOM_PLATFORM)
#ISPHAL_CUSTOM_EN := yes

ISPHAL_CUSTOM_HAL_VER := hal

ifeq ($(strip $(ISPHAL_EP_ENABLE)), 1)
    ISPHAL_EP_ENABLE  := yes
else
    ISPHAL_EP_ENABLE  := no
endif
