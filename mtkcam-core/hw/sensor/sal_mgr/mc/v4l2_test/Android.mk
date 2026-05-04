#
# mtkv4l2_ut
#
LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)

LOCAL_MODULE_TAGS := optional

LOCAL_SRC_FILES := mtklibv4l2_ut.cpp\
	p1_test_v1.cpp \
	ut_utils.cpp \
	ion_buffer.cpp \

LOCAL_CFLAGS += \
	-I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/camsys/pipe_mgr/isp7/mc \

LOCAL_CFLAGS += \
	-I$(TOP)/$(MTKCAM_LINUX_KERNEL_VERSION)/include/uapi \

LOCAL_SHARED_LIBRARIES := libutils libcutils libMtkMediaController
LOCAL_SHARED_LIBRARIES += liblog libmtkcam_ulog libmtkcam.debugwrapper

#LOCAL_SHARED_LIBRARIES += libcam.halsensor.v4l2

#ION
ifeq ($(MTK_ION_SUPPORT),yes)
	LOCAL_SHARED_LIBRARIES += libion libion_mtk
endif

# ion/ion.h : standard ion api
LOCAL_CFLAGS += -I$(TOP)/system/memory/libion/include

# libion_mtk/include/ion.h : path for mtk ion api
LOCAL_CFLAGS += -I$(MTK_PATH_SOURCE)/external

# linux/ion.h : ioctl define for ion
LOCAL_CFLAGS += -I$(TOP)/system/memory/libion/kernel-headers

# linux/ion_drv.h :define for ion_mm_data_t
#LOCAL_CFLAGS += -I$(TOP)/device/mediatek/common/kernel-headers

LOCAL_CFLAGS += \
	-I$(TOP)/external/googletest/googletest/include \

LOCAL_STATIC_LIBRARIES += libgtest libgtest_main

LOCAL_WHOLE_STATIC_LIBRARIES := \
	libmtkcam_pipemgr_utils

LOCAL_HEADER_LIBRARIES := \
	libmtkcam_pipemgr_internal_headers \
	mtkcam_interfaces_headers \
	mtkcam_halif_headers

LOCAL_MODULE := mtkv4l2_ut
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := 64

#LOCAL_MODULE_TAGS := eng
LOCAL_PRELINK_MODULE := false

include $(MTKCAM_EXECUTABLE)
