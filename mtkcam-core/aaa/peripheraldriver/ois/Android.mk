
################################################################################

LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------

# $(info "======================== OIS ============================")
# $(info "LOCAL_PATH=$(LOCAL_PATH)")
# $(info "MTKCAM_PATH_CUSTOM_PLATFORM=$(MTKCAM_PATH_CUSTOM_PLATFORM)")
# $(info "======================== OIS ============================")

#-----------------------------------------------------------
LOCAL_SRC_FILES += ois_drv.cpp


# #--------------------- Include Header Lib/CFlag -------------------------------------
# Log - mtkcam-interfaces/utils/std/Log.h
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

#
LOCAL_HEADER_LIBRARIES += libcam.hal3a.oisdrv_headers

# #----------------------- Link Library ------------------------------------
# Log
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

# Custom - lenslist.cpp
LOCAL_SHARED_LIBRARIES += libcameracustom.lens

# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.oisdrv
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

# Custom - camera_custom_lens.h
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc

LOCAL_MODULE := libcam.hal3a.oisdrv_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
