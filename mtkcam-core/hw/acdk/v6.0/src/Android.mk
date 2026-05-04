#
# libacdk
#
LOCAL_PATH := $(call my-dir)

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6989 mt6897 mt6878))

include $(CLEAR_VARS)

#
ACDK_BUILD_PURE_SMT := yes
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), none)
    ifeq ($(MTK_ACDK_BUILD_DUMMY_ENG), yes)
        ACDK_BUILD_DUMMY_ENG := yes
    else
        ACDK_BUILD_DUMMY_ENG := no
    endif
else
    ACDK_BUILD_DUMMY_ENG := no
endif

LOCAL_SRC_FILES += \
    acdk/AcdkBase.cpp \
    acdk/AcdkIF.cpp \
    acdk/AcdkMain.cpp \
    acdk/AcdkMhalBase.cpp \
    acdk/AcdkMhalVC.cpp \

LOCAL_CFLAGS += \
    -I$(LOCAL_PATH)/../inc/acdk \
    -I$(TOP)/$(MTK_PATH_COMMON)/kernel/imgsensor/inc \
    -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include \

LOCAL_CFLAGS += \
    -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/ \
    -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/sal_mgr_v2_0/mc

LOCAL_CFLAGS += \
    -I$(TOP)/system/memory/libdmabufheap/include/ \

#ifeq ($(BUILD_MTK_LDVT),yes)
#    LOCAL_CFLAGS += -DUSING_MTK_LDVT
#    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
#endif


LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libdmabufheap
LOCAL_SHARED_LIBRARIES += libmtkcam_salmgr
LOCAL_SHARED_LIBRARIES += libMtkMediaController_SAL

LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

LOCAL_WHOLE_STATIC_LIBRARIES += libcam.halsensor.custom

LOCAL_SHARED_LIBRARIES += \
        libutils \
        liblog \
        libmtkcam_ulog \
        libmtkcam.debugwrapper

LOCAL_CFLAGS += -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/gralloc_extra/include
# LOCAL_CFLAGS += -I$(TOP)/device/mediatek/$(MTKCAM_MTK_PLATFORM)/kernel-headers
LOCAL_CFLAGS += -I$(TOP)/device/mediatek/vendor/camera/kernel-headers/$(MTKCAM_MTK_PLATFORM)

LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libdl

#
LOCAL_PRELINK_MODULE := false

#
LOCAL_MODULE := libacdk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := first
#

LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -I$(MTKCAM_C_INCLUDES)

# End of common part ---------------------------------------
#
include $(MTKCAM_SHARED_LIBRARY)

#
ifeq ($(ACDK_BUILD_DUMMY_ENG),no)
include $(call all-makefiles-under, $(LOCAL_PATH))
else
include $(LOCAL_PATH)/test/Android.mk
endif
$(info ACDK_DUMMY $(ACDK_BUILD_DUMMY_ENG))

# End of platform judgement
endif