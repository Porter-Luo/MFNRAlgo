$(info "========================NELLLLLLSON AGAIN=============================")
$(info "TARGET_BUILD_VARIANT=$(TARGET_BUILD_VARIANT)")

ifneq ($(strip $(TARGET_BUILD_VARIANT)),user)
LOCAL_PATH := $(call my-dir)

#-------------------------------------------------------------------------
#                      hal3a_test
#-------------------------------------------------------------------------

include $(CLEAR_VARS)
LOCAL_CFLAGS += -DMTKCAM_ISP7_DEV
#-----------------------------------------------------------
LOCAL_SRC_FILES += Hal3A_GTest.cpp
LOCAL_SRC_FILES += Hal3AUTMetadata.cpp
LOCAL_SRC_FILES += basicFunction.cpp
#-----------------------------------------------------------
LOCAL_CFLAGS += $(MTKCAM_CFLAGS)

# LOCAL_CFLAGS += -Werror
LOCAL_CFLAGS += -ferror-limit=0
LOCAL_CFLAGS += -fexceptions

#---------------------Copy from CamCtrl----------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libutils
LOCAL_SHARED_LIBRARIES += libcutils
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_SHARED_LIBRARIES += libmtkcam_stdutils
LOCAL_SHARED_LIBRARIES += libmtkcam_debugutils
LOCAL_SHARED_LIBRARIES += libmtkcam.debugwrapper
LOCAL_SHARED_LIBRARIES += libmtkcam_modulehelper
LOCAL_SHARED_LIBRARIES += libmtkcam_metadata
LOCAL_SHARED_LIBRARIES += libmtkcam_metastore
LOCAL_SHARED_LIBRARIES += libmtkcam_imgbuf_v2
LOCAL_SHARED_LIBRARIES += libmtkcam_hwutils
LOCAL_SHARED_LIBRARIES += libmtkcam.logicalcaminfoprovider
LOCAL_SHARED_LIBRARIES += libmtkcam_hal_core_provider
LOCAL_SHARED_LIBRARIES += libcam.hal3a.3aProvider
#
# [AAA-ISP]
LOCAL_SHARED_LIBRARIES += libcam.halisp.utils
LOCAL_SHARED_LIBRARIES += libcam.halisp.v4l2
LOCAL_SHARED_LIBRARIES += libcam.hal3a.ctrl
LOCAL_SHARED_LIBRARIES += libcam.peripheralcontroller
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProvider
LOCAL_SHARED_LIBRARIES += libcam.halisp.TuningDataProviderFactory
LOCAL_SHARED_LIBRARIES += libcam.hal3a.utils
#
# [HW/CAMSYS]
LOCAL_SHARED_LIBRARIES += libmtkcam_pipemgr
LOCAL_SHARED_LIBRARIES += libmtkcam_request_requlator
LOCAL_SHARED_LIBRARIES += libmtkcam_camcoordinator
#
# [Sensor]
LOCAL_SHARED_LIBRARIES += libmtkcam_sysutils
LOCAL_SHARED_LIBRARIES += libcam.utils.sensorprovider
LOCAL_SHARED_LIBRARIES += libcam.halsensor
#
# [GTest]
LOCAL_STATIC_LIBRARIES += libgtest libgtest_main

#--------------------header library-------------------------
LOCAL_HEADER_LIBRARIES += libhal3a_headers
LOCAL_HEADER_LIBRARIES += libisphal_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_utils_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_peripheralcontroller_headers
LOCAL_HEADER_LIBRARIES += libcam.hal3a.v3.strobe_headers
LOCAL_HEADER_LIBRARIES += mtkcam_interfaces_headers
LOCAL_HEADER_LIBRARIES += libcam_db_ext_headers libcam_db_module_headers
LOCAL_HEADER_LIBRARIES += libcam_metabuffer_headers
LOCAL_HEADER_LIBRARIES += mtkcam_halif_headers
LOCAL_HEADER_LIBRARIES += libcam_halisp_imp_headers
LOCAL_HEADER_LIBRARIES += libisphalplugin_headers
LOCAL_HEADER_LIBRARIES += lib_idxmgr_impl_headers
LOCAL_HEADER_LIBRARIES += libcam_tone_mgr_v4l2_headers
#---------------------NELSON ADDED--------------------------
LOCAL_MODULE := hal3a_test
LOCAL_MODULE_TAGS := optional
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_MULTILIB := 64
include $(MTKCAM_BUILD_NATIVE_TEST)
#-----------------------------------------------------------

endif
