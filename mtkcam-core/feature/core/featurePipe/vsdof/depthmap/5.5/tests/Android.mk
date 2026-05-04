#
# featurePipeTest.depthmap.full
#
LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/effectHal.mk
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/feature/common/vsdof/vsdof_common.mk
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

LOCAL_SRC_FILES += \
    main.cpp \
    pipe.cpp

LOCAL_SRC_FILES += \
    common/BaseTest.cpp \
    common/ImgParamSetting.cpp \
    common/TestUtil.cpp

LOCAL_HEADER_LIBRARIES += $(MTKCAM_INCLUDE_HEADER_LIB)
LOCAL_HEADER_LIBRARIES += \
    libmtkcam_core_headers \
    libmtkcam_android_headers \
    nlohmann-json_headers \
    libcameracustom_headers \
    libcam_db_ext_headers \
    libcam_db_module_headers \
    libmtkcam_featurepipe_core_headers \
    libdepthmappipe_headers

LOCAL_WHOLE_STATIC_LIBRARIES += \
    libmtkcam.featurepipe.core

LOCAL_STATIC_LIBRARIES += libgtest

LOCAL_SHARED_LIBRARIES += \
    liblog \
    libutils \
    libcutils \
    libmtkcam_ulog \
    libmtkcam_stdutils \
    libmtkcam_tuning_utils \
    libmtkcam_modulehelper \
    libmtkcam.debugwrapper \
    libmtkcam_metadata \
    libmtkcam_imgbuf_v2 \
    libmtkcam_perfctrl \
    libmtkcam.featurepipe.depthmap \
    libmtkcam_exif \
    libfeature.face \
    libfeature.vsdof.hal \
    libfeature.stereo.provider \
    libeffecthal.base \
    libimgsys_main \
    libcameracustom \
    libcam.feature_utils

# Needs when partial builds
LOCAL_SHARED_LIBRARIES += \
    libcamalgo.rotate \
    libmtkcam_simager \
    libcam.halsensor \
    libmtkcam_hwutils_poweronoffcontroller \
    libmtkcam.logicalmodule \
    libmtkcam.logicalcaminfoprovider

LOCAL_CPPFLAGS += -fexceptions
LOCAL_CFLAGS += -DGTEST

LOCAL_MULTILIB := first
LOCAL_MODULE := featurePipeTest.depthmap.full
LOCAL_MODULE_TAGS := tests
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

include $(MTKCAM_EXECUTABLE)
