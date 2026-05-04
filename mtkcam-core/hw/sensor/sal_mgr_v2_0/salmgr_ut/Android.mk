#
# mtkcam_salmgr_ut
#
LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)

LOCAL_MODULE_TAGS := optional

LOCAL_SRC_FILES := SALMgr_test.cpp\

LOCAL_CFLAGS += \
	-I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/sal_mgr_v2_0/mc/ \

LOCAL_CFLAGS += \
	-I$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include \

LOCAL_CFLAGS += \
	-I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/ \

LOCAL_CFLAGS += \
	-I$(TOP)/$(MTKCAM_LINUX_KERNEL_VERSION)/include/uapic \

LOCAL_SHARED_LIBRARIES := libutils libcutils libMtkMediaController_SAL
LOCAL_SHARED_LIBRARIES += liblog libmtkcam_ulog libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libdmabufheap
LOCAL_SHARED_LIBRARIES += libmtkcam_salmgr

LOCAL_STATIC_LIBRARIES += libgtest libgtest_main

LOCAL_HEADER_LIBRARIES := \
	mtkcam_interfaces_headers \
	mtkcam_halif_headers

LOCAL_MODULE := mtkcam_salmgr_ut
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := 64

#LOCAL_MODULE_TAGS := eng
LOCAL_PRELINK_MODULE := false

include $(MTKCAM_EXECUTABLE)
