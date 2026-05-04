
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
LOCAL_SRC_FILES += flicker_test.cpp

# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.flicker.v4l2_headers libmtkcam_peripheralcontroller_headers

# #----------------------- Link Library ------------------------------------
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcam.hal3a.v3.flicker.v4l2
# #-----------------------------------------------------------
LOCAL_MODULE := test_flicker
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_EXECUTABLE)
