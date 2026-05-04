
################################################################################

LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------

# $(info "======================== TOF ============================")
# $(info "LOCAL_PATH=$(LOCAL_PATH)")
# $(info "MTKCAM_PATH_CUSTOM_PLATFORM=$(MTKCAM_PATH_CUSTOM_PLATFORM)")
# $(info "======================== TOF ============================")

#-----------------------------------------------------------
LOCAL_SRC_FILES += tof_drv.cpp


# #--------------------- Include Header Lib/CFlag -------------------------------------
# Log - mtkcam-interfaces/utils/std/Log.h
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

#
LOCAL_HEADER_LIBRARIES += libcam.hal3a.tofdrv_headers

# #----------------------- Link Library ------------------------------------
# Log
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.tofdrv
LOCAL_MODULE_CLASS := SHARED_LIBRARIES
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

#-----------------------------------------------------------
include $(MTKCAM_SHARED_LIBRARY)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#include $(call all-makefiles-under,$(LOCAL_PATH))

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core

LOCAL_MODULE := libcam.hal3a.tofdrv_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
