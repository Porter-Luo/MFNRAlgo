
################################################################################

LOCAL_PATH := $(call my-dir)

################################################################################
#
################################################################################
include $(CLEAR_VARS)
#-----------------------------------------------------------

#--------------------include define-------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

$(info "========================ISP7SP : PD_STAT_MGR============================")

#-----------------------------------------------------------
LOCAL_SRC_FILES += pd_stat_mgr.cpp


# #--------------------- Include Header Lib/CFlag -------------------------------------
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)
# pd_stat_mgr
LOCAL_HEADER_LIBRARIES += libcam.hal3a.pdstatmgr_headers

# metabuffer
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

LOCAL_HEADER_LIBRARIES += libcam.hal3a.aaa_common_headers

# #----------------------- Link Library ------------------------------------
# ULog
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

LOCAL_SHARED_LIBRARIES += libcam.hal3a.afassitmgr

# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.pdstatmgr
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

#--------------------include define-------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)
LOCAL_EXPORT_C_INCLUDE_DIRS += $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/include

LOCAL_MODULE := libcam.hal3a.pdstatmgr_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
