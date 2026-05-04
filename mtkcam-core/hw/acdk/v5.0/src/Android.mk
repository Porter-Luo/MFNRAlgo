#
# libacdk
#
LOCAL_PATH := $(call my-dir)

ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886 ))

include $(CLEAR_VARS)
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/driver.mk

#
ACDK_BUILD_PURE_SMT := yes
ifeq ($(MTKCAM_TARGET_BOARD_PLATFORM), none)
    ifeq ($(MTK_ACDK_BUILD_DUMMY_ENG), yes)
        ACDK_BUILD_DUMMY_ENG := yes
    else
        ACDK_BUILD_DUMMY_ENG := no
    endif
else
    ACDK_BUILD_DUMMY_ENG := no
endif

LOCAL_SRC_FILES += \
    acdk/AcdkBase.cpp \
    acdk/AcdkIF.cpp \
    acdk/AcdkMain.cpp \
    acdk/AcdkMhalBase.cpp \
    acdk/AcdkMhalVC.cpp \
    acdk/AcdkUtility.cpp \

LOCAL_SRC_FILES += \
    surfaceview/AcdkSurfaceView.cpp \


# Note: "/bionic" and "/external/stlport/stlport" is for stlport.
LOCAL_C_INCLUDES += \
    $(LOCAL_PATH)/../inc/acdk \
    $(TOP)/hardware/libhardware/include/ \
    $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning \
    $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa \
    $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc \
    $(TOP)/$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/debug_exif/aaa \
    $(TOP)/$(MTK_PATH_COMMON)/kernel/imgsensor/inc \
    $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include \


LOCAL_C_INCLUDES += \
        $(LOCAL_PATH)/pipemgr \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/utils/mc \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/utils/mc/v4l2_device \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/include \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/include \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-interfaces/include \
        $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/aaa_v4l2/aaahal/include/public/interface_buf \
        $(TOP)/system/core/libutils/include

LOCAL_C_INCLUDES += \
        $(TOP)/system/memory/libdmabufheap/include/ \

LOCAL_C_INCLUDES += $(TOPDIR)system/core/include \
                     $(TOP)/system/core/libion/include

LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/include/$(MTKCAM_DRV_PLATFORM)/drv

ifeq ($(MTK_M4U_SUPPORT),yes)
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/m4u/$(MTKCAM_TARGET_BOARD_PLATFORM)
endif
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/jpeg/include

#ifeq ($(MTK_ION_SUPPORT), yes)
LOCAL_CFLAGS += -DUSING_MTK_ION
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/external/libion_mtk/include
#endif
LOCAL_HEADER_LIBRARIES += device_kernel_headers
LOCAL_HEADER_LIBRARIES += libcam_isp_6s_headers
# Add a define value that can be used in the code to indicate that it's using LDVT now.
# For print message function when using LDVT.
# Note: It will be cleared by "CLEAR_VARS", so if it is needed in other module, it
# has to be set in other module again.

ifeq ($(BUILD_MTK_LDVT),yes)
    LOCAL_CFLAGS += -DUSING_MTK_LDVT
    LOCAL_WHOLE_STATIC_LIBRARIES += libuvvf
endif

LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libdmabufheap

LOCAL_SHARED_LIBRARIES += libmtkcam_synchelper
LOCAL_SHARED_LIBRARIES += libmtkcam_pipemgr
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
#-----------------------------------------------------------
LOCAL_HEADER_LIBRARIES += libmtkcam_core_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += mtk_kernel_headers.$(MTKCAM_MTK_PLATFORM)

LOCAL_WHOLE_STATIC_LIBRARIES += libcam.halsensor.custom

LOCAL_SHARED_LIBRARIES += \
        libutils \
        liblog \
        libmtkcam_ulog \
        libmtkcam.debugwrapper

LOCAL_SHARED_LIBRARIES += libutils libcutils libmtkcam_stdutils liblog libmtkcam_ulog libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_pipemgr

LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/gralloc_extra/include





# add for imemdrv due to AOSP ION
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/drv/include/isp_6s

#
LOCAL_HEADER_LIBRARIES += device_kernel_headers

# add for imemdrv due to AOSP ION
LOCAL_HEADER_LIBRARIES += libcam_isp_6s_headers

# add for imemdrv due to AOSP ION
#LOCAL_SHARED_LIBRARIES += libmtkcam_imem



ifeq ($(MTK_M4U_SUPPORT),yes)
LOCAL_SHARED_LIBRARIES += libm4u
endif

LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libdl

LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
ifeq ($(MTK_ION_SUPPORT),yes)
LOCAL_SHARED_LIBRARIES += libion libion_mtk
endif

ifeq ($(ACDK_BUILD_DUMMY_ENG),no)
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libJpgEncPipe
endif

LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
#
LOCAL_PRELINK_MODULE := false

#
LOCAL_MODULE := libacdk
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := first
#

#
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

#LOCAL_CFLAGS += -DACDK_CAMERA_3A
#LOCAL_CFLAGS += -DACDK_BYPASS_P2

ifeq ($(ACDK_BUILD_DUMMY_ENG),yes)
    LOCAL_CFLAGS += -DACDK_DUMMY_ENG
endif
ifeq ($(ACDK_BUILD_PURE_SMT),yes)
    LOCAL_CFLAGS += -DACDK_PURE_SMT
endif

ifneq (,$(filter $(strip $(MTKCAM_DRV_PLATFORM)), mt6739 mt6761 mt8168))
    LOCAL_CFLAGS += -DACDK_IPBASE_ISP30_SUPPORT
endif

ifneq (,$(filter $(strip $(MTKCAM_DRV_PLATFORM)), mt6885 mt6873 mt6893))
    LOCAL_CFLAGS += -DACDK_ENABLE_VC_OUTPUT
endif

ifneq (,$(filter $(strip $(MTKCAM_DRV_PLATFORM)), mt6885 mt6873 mt6853 mt6833 mt6893))
    LOCAL_CFLAGS += -DACDK_EN_COMMON_DISPLAY
endif
#-----------------------------------------------------------
LOCAL_C_INCLUDES += $(MTKCAM_C_INCLUDES)

LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/gralloc_extra/include
LOCAL_C_INCLUDES += $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam/include


#-----------------------------------------------------------
LOCAL_C_INCLUDES += $(TOP)/system/media/camera/include
# End of common part ---------------------------------------
#
include $(MTKCAM_SHARED_LIBRARY)

#
ifeq ($(ACDK_BUILD_DUMMY_ENG),no)
include $(call all-makefiles-under, $(LOCAL_PATH))
else
include $(LOCAL_PATH)/test/Android.mk
endif
$(info ACDK_DUMMY $(ACDK_BUILD_DUMMY_ENG))

# End of platform judgement
endif
