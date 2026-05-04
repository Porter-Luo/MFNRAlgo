LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)

LOCAL_SRC_FILES := v4l2_subdev_test.c
LOCAL_CFLAGS := -Wall -Werror

LOCAL_MODULE := v4l2_subdev_test
LOCAL_MODULE_OWNER := mtk
LOCAL_PROPRIETARY_MODULE := true

include $(MTKCAM_EXECUTABLE)
