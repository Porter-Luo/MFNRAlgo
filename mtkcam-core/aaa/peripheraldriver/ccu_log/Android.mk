################################################################################
#
################################################################################

LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)

#-----------------------------------------------------------
#sinclude $(MTK_PATH_SOURCE)/hardware/mtkcam/mtkcam.mk

#-----------------------CCU options-------------------------
LOCAL_SRC_FILES += src/ccu_udrv.cpp
LOCAL_SRC_FILES += src/ccu_mgr.cpp
LOCAL_SRC_FILES += src/ccu_drvutil.cpp
#Feature options
FEATURE_CFLAGS :=

ifeq ($(TARGET_BUILD_VARIANT), user)
FEATURE_CFLAGS += -DCCU_IS_USER_LOAD
endif

LIBCCU_DRV_SRC_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/peripheraldriver/ccu_log

LOCAL_CFLAGS += $(FEATURE_CFLAGS)

#-----------------------------------------------------------
ifeq ($(TARGET_BUILD_VARIANT), user)
MTKCAM_LOGENABLE_DEFAULT   := 0
else
MTKCAM_LOGENABLE_DEFAULT   := 1
endif

#-----------------------------------------------------------
LOCAL_CFLAGS += -DMTKCAM_LOGENABLE_DEFAULT=$(MTKCAM_LOGENABLE_DEFAULT)
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
#
# Add a define value that can be used in the code to indicate that it's using LDVT now.
# For print message function when using LDVT.
# Note: It will be cleared by "CLEAR_VARS", so if this line needed in other module, it
# have to be set in other module again.
#-----------------------------------------------------------
LOCAL_WHOLE_STATIC_LIBRARIES +=
#
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libc++
# ULog
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
#imgbuf
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
# Properties
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper

LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers

# LOCAL_STATIC_LIBRARIES += lib3a.ccu.headers

LOCAL_EXPORT_C_INCLUDE_DIRS += $(LIBCCU_DRV_SRC_PATH)/include
#-----------------------------------------------------------
LOCAL_MODULE := lib3a.cculog
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
include $(MTKCAM_SHARED_LIBRARY)
#-----------------------------------------------------------


