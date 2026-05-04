
LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)

LOCAL_MODULE_TAGS := optional

LOCAL_SRC_FILES := \
	MtkCameraV4L2API.cpp \
	MtkMediaController.cpp \
	MediaEntity.cpp \
	MediaCtrlConfig.cpp \
	v4l2_device/v4l2_device.cpp \
	v4l2_device/v4l2_video_node.cpp \
	v4l2_device/v4l2_subdevice.cpp

LOCAL_CFLAGS:= \
	-I$(TOP)/$(MTKCAM_LINUX_KERNEL_VERSION)/include/uapi \
	-I$(TOP)/device/mediatek/vendor/camera/ \
	-I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/utils/mc \
	-I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/utils \
	-I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/sal_mgr_v2_0

LOCAL_WHOLE_STATIC_LIBRARIES := \
	libmtkcam_pipemgr_utils

LOCAL_SHARED_LIBRARIES :=       \
	libutils                \
	libcutils               \
	liblog \
	libmtkcam_ulog \
	libmtkcam.debugwrapper

LOCAL_HEADER_LIBRARIES := \
	libmtkcam_pipemgr_internal_headers

LOCAL_MODULE := libMtkMediaController_SAL
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := both

include $(MTKCAM_SHARED_LIBRARY)
include $(call all-makefiles-under,$(LOCAL_PATH))
