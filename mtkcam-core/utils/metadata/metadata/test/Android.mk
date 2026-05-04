
################################################################################
#
################################################################################

LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

#-----------------------------------------------------------
LOCAL_SRC_FILES += test_metadata.cpp

#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
#
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#
#-----------------------------------------------------------
LOCAL_WHOLE_STATIC_LIBRARIES +=
#
#-----------------------------------------------------------
LOCAL_STATIC_LIBRARIES += libgtest
#
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_custom.metadata
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

# LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
# use static library for download testing#################################################
LOCAL_STATIC_LIBRARIES += libmtkcam_metadata.container
LOCAL_STATIC_LIBRARIES += libmtkcam_metadata.vendortag
LOCAL_STATIC_LIBRARIES += libmtkcam_metadata.getDumpFilenamePrefix
# use static library for download testing#################################################

#-----------------------------------------------------------
LOCAL_MODULE := camtest_metadata
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
#
#-----------------------------------------------------------
LOCAL_PRELINK_MODULE := false

#-----------------------------------------------------------
include $(MTKCAM_EXECUTABLE)

#-----------------------------------------------------------
#include $(call all-makefiles-under,$(LOCAL_PATH))


