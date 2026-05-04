#
# camshottest
#
LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)
#-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/mtkcam.mk

LOCAL_MODULE_TAGS := optional
#
LOCAL_SRC_FILES := \
    main.cpp \
    test_mdk.cpp

#
#-----------------------------------------------------------
LOCAL_CFLAGS += -I$(MTKCAM_C_INCLUDES)

LOCAL_CFLAGS += -I$(TOP)/system/media/camera/include
LOCAL_CFLAGS += -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/gralloc_extra/include

LOCAL_CFLAGS += \
    -I$(LOCAL_PATH)/../../inc/acdk \
    -I$(TOP)/$(MTK_PATH_COMMON)/kernel/imgsensor/inc \
    -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include \
    -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-halif/include \
    -I$(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/include \

#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

$(info mtkcam-core_acdk_src_test   MTKCAM_CFLAGS)
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata

LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libdl
#
LOCAL_STATIC_LIBRARIES := \

#
CAMSHOT_TEST_USE_DYN_ENTRY := yes

ifeq ($(CAMSHOT_TEST_USE_DYN_ENTRY),yes)
LOCAL_SHARED_LIBRARIES += libacdk
LOCAL_CFLAGS += -DUSE_DYN_ENTRY
else
LOCAL_WHOLE_STATIC_LIBRARIES := libacdk_entry_mdk
endif

#-----------------------------------------------------------
LOCAL_MODULE := acdk_camshottest
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_PRELINK_MODULE := false

$(info mtkcam-core_acdk_src_testd_B $(MTKCAM_EXECUTABLE))
$(info mtkcam-core_acdk_src_testd_M $(MTKCAM_EXECUTABLE))

include $(MTKCAM_EXECUTABLE)

#-----------------------------------------------------------
#include $(call all-makefiles-under,$(LOCAL_PATH))
