LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)

USING_SAL_1_0 := mt8195 mt6983 mt6879 mt6895 mt8188 mt6985 mt6886
USING_LEGACY_SENTEST:= mt8195 mt6983 mt6879 mt6895 mt8188 mt6985 mt6886

#-----------------------------------------------------------
-include $(TOP)/$(MTK_PATH_SOURCE)/hardware/mtkcam-core/mtkcam.mk
#-----------------------------------------------------------
LOCAL_CFLAGS := -I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/test
LOCAL_CFLAGS += -I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/

LOCAL_CFLAGS += $(MTKCAM_CFLAGS)
LOCAL_CFLAGS += -DMTKCAM_LOGENABLE_DEFAULT=$(MTKCAM_LOGENABLE_DEFAULT)

ifneq (, $(findstring $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), $(USING_SAL_1_0)))
	LOCAL_CFLAGS += -DSENTEST_LEGACY
	LOCAL_CFLAGS += -I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/sal_mgr/mc
	LOCAL_CFLAGS += -I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/test/sentest_legacy
else
	LOCAL_CFLAGS += -I$(MTK_PATH_SOURCE)/hardware/mtkcam-core/hw/sensor/sal_mgr_v2_0/mc
	LOCAL_CFLAGS += -I$(TOP)/device/mediatek/vendor/camera/
endif


LOCAL_SRC_FILES := main_sensor.cpp
LOCAL_SRC_FILES += sensor-entity_test.cpp

ifneq (, $(findstring $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), $(USING_SAL_1_0)))
	LOCAL_SRC_FILES += sentest_legacy/drl_sensor_test.cpp
else
	LOCAL_SRC_FILES += drl_main.cpp
	LOCAL_SRC_FILES += drl_sensor_test_case.cpp
	LOCAL_SRC_FILES += drl_utility.cpp
endif

ifneq (, $(findstring $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), $(USING_LEGACY_SENTEST)))
	LOCAL_CFLAGS += -DIS_LEGACY_SENTEST
endif
#-----------------------------------------------------------
LOCAL_SHARED_LIBRARIES += liblog
LOCAL_SHARED_LIBRARIES += libmtkcam_ulog
LOCAL_HEADER_LIBRARIES += mtkcam_interface_headers
LOCAL_HEADER_LIBRARIES += libmtkcam_android_headers
LOCAL_HEADER_LIBRARIES += mtkcamcore.sensor.kernel_headers
LOCAL_SHARED_LIBRARIES += libcutils libc++ libutils
LOCAL_SHARED_LIBRARIES += libcam.halsensor
LOCAL_SHARED_LIBRARIES += libmtkcam_salmgr
LOCAL_SHARED_LIBRARIES += libMtkMediaController_SAL
LOCAL_SHARED_LIBRARIES += libdmabufheap
#-----------------------------------------------------------
LOCAL_MODULE := sentest_v4l2
LOCAL_MODULE_TAGS := optional
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_PRELINK_MODULE := false
#-----------------------------------------------------------
include $(MTKCAM_EXECUTABLE)