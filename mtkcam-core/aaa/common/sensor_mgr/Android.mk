
################################################################################

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895))
LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------

#-----------------------------------------------------------
LOCAL_SRC_FILES += sensor_mgr.cpp
LOCAL_SRC_FILES += sensor_mgr_if.cpp

############################
# aaa_mgr_public_if.h end
############################

LOCAL_HEADER_LIBRARIES += libcameracustom.camera.sensors_header
LOCAL_HEADER_LIBRARIES += libcam.hal3a.sensormgr_headers
LOCAL_SHARED_LIBRARIES += lib3a.alsflicker
LOCAL_SHARED_LIBRARIES += lib3a.sensors.flicker
LOCAL_SHARED_LIBRARIES += lib3a.sensors.color
LOCAL_SHARED_LIBRARIES += libcameracustom.camera.sensors

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include
# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.v3.sensor.v4l2
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include

LOCAL_MODULE := libcam.hal3a.sensormgr_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
endif
