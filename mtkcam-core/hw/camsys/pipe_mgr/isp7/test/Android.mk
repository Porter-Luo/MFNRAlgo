#
# mtkcam_pipemgr_ut
#
LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)

LOCAL_MODULE_TAGS := optional

LOCAL_SRC_FILES := pipemgr_test.cpp

ifndef AAA_ISP_NOT_READY
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
endif

LOCAL_C_INCLUDES:= \
        $(TOP)/$(MTKCAM_LINUX_KERNEL_VERSION)/include/uapi \
        $(TOP)/$(MTK_PATH_SOURCE)/mtkcam-core/include/mtkcam-core/hw/camsys/pipe_mgr \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/camsys/pipe_mgr \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/camsys/pipe_mgr/isp7 \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/include \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/isp/7/include \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/camsys/pipe_mgr/isp7/mc

LOCAL_SHARED_LIBRARIES := libutils libcutils libmtkcam_stdutils liblog libmtkcam_ulog libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_pipemgr libmtkcam_imgbuf_v2 libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_camsys_sensor_utils

ifndef AAA_ISP_NOT_READY
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam.logicalmodule
# [AAA-ISP]
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcam.peripheralcontroller
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils_poweronoffcontroller
endif

LOCAL_C_INCLUDES += \
    $(TOP)/external/googletest/googletest/include

LOCAL_STATIC_LIBRARIES += libgtest libgtest_main

LOCAL_HEADER_LIBRARIES += \
    mtkcam_interfaces_headers \
    device_kernel_headers_sys

LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers

ifndef AAA_ISP_NOT_READY
# [AAA-ISP]
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
endif

LOCAL_MODULE := mtkcam_pipemgr_ut
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := 64

LOCAL_PRELINK_MODULE := false

include $(MTKCAM_EXECUTABLE)
