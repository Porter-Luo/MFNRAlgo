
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

$(info "========================AF_ASSIST_MGR_71============================")

#-----------------------------------------------------------
LOCAL_SRC_FILES += af_assist_mgr.cpp
LOCAL_SRC_FILES += af_assist_mgr_if.cpp
LOCAL_SRC_FILES += algo_flow/af_assist_flow_if.cpp
LOCAL_SRC_FILES += algo_flow/af_assist_flow.cpp
LOCAL_SRC_FILES += algo_flow/af_assist_flow_dual.cpp
LOCAL_SRC_FILES += algo_flow/af_assist_flow_open.cpp
LOCAL_SRC_FILES += algo_flow/af_assist_flow_cus.cpp

# #--------------------- Include Header Lib/CFlag -------------------------------------
# Custom - Camera AF Assist Mgr
LOCAL_HEADER_LIBRARIES += libcamera.custom.af_assist_common_headers
# Mtkcam-core - Camera AF Assist Mgr
LOCAL_HEADER_LIBRARIES += libcam.hal3a.afassitmgr_headers
# LOCAL_HEADER_LIBRARIES += libcam.hal3a.afassitmgr_include_headers

# ULog - mtkcam-interfaces/utils/std/ULog.h
# Thread - mtkcam-interfaces/def/PriorityDefs.h
# Properties - mtkcam-interfaces/utils/debug/Properties.h
# LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

# LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
# #--------------------- Include Header Lib/CFlag -------------------------------------

# Thread
LOCAL_HEADER_LIBRARIES += libutils_headers

# metabuffer
# LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers

# #----------------------- Link Library ------------------------------------
# ULog
# LOCAL_SHARED_LIBRARIES += liblog
# LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
# LOCAL_SHARED_LIBRARIES += libmtkcam_ulog

# Properties
# LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

# Thread

# Custom - Camera AF Assist Mgr
LOCAL_SHARED_LIBRARIES += libcamera.custom.af_assist_mgr
LOCAL_SHARED_LIBRARIES += libcamera.custom.af_assist_buf_mgr
LOCAL_SHARED_LIBRARIES += libcamera.custom.af_assist_buf_mgr_open
LOCAL_SHARED_LIBRARIES += libcamera.custom.af_assist_pdp

# Default algo
LOCAL_SHARED_LIBRARIES += lib3a.af.assist

# Customized DB
LOCAL_SHARED_LIBRARIES += libSQLiteModule_VER_ALL
LOCAL_CFLAGS += -DSHARE_IS_RTTI_DISABLED=1

LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/include

# #-----------------------------------------------------------
LOCAL_MODULE := libcam.hal3a.afassitmgr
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

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LOCAL_PATH)/include

LOCAL_MODULE := libcam.hal3a.afassitmgr_headers
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_BUILD_HEADER_LIBRARY)

include $(CLEAR_VARS)
