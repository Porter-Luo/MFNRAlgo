LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)

USING_SAL_1_0_PLATFORM  := mt8195 mt6983 mt6879 mt6895 mt8188 mt6985 mt6886

#
# libmtkcam_salmgr
#

ifeq (, $(findstring $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), $(USING_SAL_1_0_PLATFORM)))

LOCAL_MODULE_TAGS := optional

LOCAL_SRC_FILES := ut_utils.cpp \
	SALMgr.cpp

LOCAL_CFLAGS += \
	-I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/sal_mgr_v2_0/mc/ \

LOCAL_CFLAGS += \
	-I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/ \

LOCAL_CFLAGS += \
	-I$(TOP)/$(MTKCAM_LINUX_KERNEL_VERSION)/include/uapic \

LOCAL_CFLAGS += \
	-I$(TOP)/device/mediatek/vendor/camera/kernel-headers \

LOCAL_SHARED_LIBRARIES := libutils libcutils libMtkMediaController_SAL
LOCAL_SHARED_LIBRARIES += liblog libmtkcam_ulog libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libdmabufheap

LOCAL_CFLAGS += \
	-I$(TOP)/external/googletest/googletest/include \

LOCAL_STATIC_LIBRARIES += libgtest libgtest_main

LOCAL_HEADER_LIBRARIES := \
	mtkcam_interfaces_headers \
	mtkcam_halif_headers

LOCAL_MODULE := libmtkcam_salmgr
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := 64

#LOCAL_MODULE_TAGS := eng
LOCAL_PRELINK_MODULE := false

include $(MTKCAM_SHARED_LIBRARY)
include $(call all-makefiles-under, $(LOCAL_PATH))

endif
