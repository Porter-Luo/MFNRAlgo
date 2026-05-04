#-----------------------------------------------------------
# 3A Co-platform seting
#-----------------------------------------------------------

MTKCAM_IS_IP_BASE := 0
MTKCAM_COMMON_AAA_HAL_CTRL_VERSION := v1.0
MTKCAM_AAA_HAL_PLATFORM := ISP7S

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895))
MTKCAM_COMMON_AAA_HAL_CTRL_VERSION := v1.0
MTKCAM_AAA_HAL_PLATFORM := ISP7
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6985 mt6886))
MTKCAM_COMMON_AAA_HAL_CTRL_VERSION := v1.0
MTKCAM_AAA_HAL_PLATFORM := ISP7S
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6897 mt6989 mt6878))
MTKCAM_COMMON_AAA_HAL_CTRL_VERSION := v1.0
MTKCAM_AAA_HAL_PLATFORM := ISP7SP
else
MTKCAM_COMMON_AAA_HAL_CTRL_VERSION := v2.0
MTKCAM_AAA_HAL_PLATFORM := ISP7S
endif

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6878))
LOCAL_CFLAGS += -DCAM3_RGBW_DISABLE=1
LOCAL_CFLAGS += -DCAM3_CAC_DISABLE=1
endif

$(info "========================aaa.MK=============================")
$(info "MTKCAM_TARGET_BOARD_PLATFORM=$(MTKCAM_TARGET_BOARD_PLATFORM)")
$(info "MTKCAM_COMMON_AAA_HAL_CTRL_VERSION=$(MTKCAM_COMMON_AAA_HAL_CTRL_VERSION)")
$(info "MTKCAM_AAA_HAL_PLATFORM=$(MTKCAM_AAA_HAL_PLATFORM)")
$(info "========================aaa.MK=============================")

#for user_load judgment
ifeq ($(TARGET_BUILD_VARIANT), user)
LOCAL_CFLAGS += -DIS_BUILD_USER=1
else
LOCAL_CFLAGS += -DIS_BUILD_USER=0
endif
