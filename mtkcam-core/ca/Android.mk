LOCAL_PATH := $(call my-dir)

########## internal header library ##########
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam_ca_internal_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/include

include $(MTKCAM_BUILD_HEADER_LIBRARY)


########## shared library ##########
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam_ca
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

LOCAL_SRC_FILES := \
	CameraAlgorithmFactoryImpl.cpp \
	CameraAlgorithmSerializer.cpp \
	CameraAlgorithmProxy.cpp \
	CameraAlgorithmStub.cpp

LOCAL_HEADER_LIBRARIES := \
	libmtkcam_ca_internal_headers \
	libmtkcam_ipc_core_internal_headers \
	mtkcam_interfaces_headers

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libcutils \
	libmtkcam_ipc_core \
	libmtkcam_sysutils \
	libmtkcam_ulog

LOCAL_CPPFLAGS := -Werror

include $(MTKCAM_SHARED_LIBRARY)

########## test executable ##########
include $(CLEAR_VARS)

LOCAL_MODULE := main_ca_test
LOCAL_MODULE_TAGS := tests
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

LOCAL_SRC_FILES := \
	tests/TestBase.cpp \
	tests/serializer.cpp \
	tests/ca.cpp

LOCAL_HEADER_LIBRARIES := \
	libmtkcam_ca_internal_headers \
	mtkcam_interfaces_headers

LOCAL_STATIC_LIBRARIES := \
	libgtest \
	libgtest_main

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libcutils \
	libmtkcam_ipc_core \
	libmtkcam_sysutils \
	libmtkcam_ca \
	libmtkcam.debugwrapper \
	libmtkcam_ulog

LOCAL_CPPFLAGS := -Werror

#include $(MTKCAM_BUILD_NATIVE_TEST)
