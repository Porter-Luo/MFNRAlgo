
################################################################################

LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------

# $(info "======================== Ircut ============================")
# $(info "LOCAL_PATH=$(LOCAL_PATH)")
# $(info "MTKCAM_PATH_CUSTOM_PLATFORM=$(MTKCAM_PATH_CUSTOM_PLATFORM)")
# $(info "======================== Ircut ============================")

#-----------------------------------------------------------
LOCAL_SRC_FILES += ircut_drv.cpp

# Custom - camera_custom_lens.h
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc

# #--------------------- Include Header Lib/CFlag -------------------------------------
# Log - mtkcam-interfaces/utils/std/Log.h
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

#
LOCAL_HEADER_LIBRARIES += libcam.hal3a.ircutdrv_headers

# #----------------------- Link Library ------------------------------------
# Log
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

# Custom - lenslist.cpp
LOCAL_SHARED_LIBRARIES += libcameracustom

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 mt6897 mt6989 mt6878))
LOCAL_SHARED_LIBRARIES += libcameracustom.lens
else
ifeq ($(strip $(ISPHAL_CUSTOM_VER)),70)
LOCAL_SHARED_LIBRARIES += libcameracustom.lens
endif
endif

# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.ircutdrv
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

LOCAL_MODULE := libcam.hal3a.ircutdrv_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
