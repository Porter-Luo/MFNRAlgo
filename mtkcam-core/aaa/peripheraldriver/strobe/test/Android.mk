
################################################################################

LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/aaahal/source/Hal3A/hal3a.mk

#-----------------------------------------------------------
LOCAL_SRC_FILES += strobe_test.cpp

# #--------------------- Include Header Lib/CFlag -------------------------------------
#LOCAL_HEADER_LIBRARIES += libhardware_headers libandroid_sensor_headers libmtkcam_headers
#LOCAL_HEADER_LIBRARIES += libcutils_headers libutils_headers libsystem_headers
#LOCAL_HEADER_LIBRARIES += libmtkcam_flickerhal_headers libhal3a_headers
#LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.flash.v4l2_headers

# #----------------------- Link Library ------------------------------------
#LOCAL_SHARED_LIBRARIES += libcam.hal3a
#LOCAL_SHARED_LIBRARIES += liblog
#LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.strobe
# #-----------------------------------------------------------
LOCAL_MODULE := test_strobe
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_EXECUTABLE)
