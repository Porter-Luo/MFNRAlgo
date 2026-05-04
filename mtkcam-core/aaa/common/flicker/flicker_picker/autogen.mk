#################### Variable setting ####################
MY_MTK_PLATFORM := $(MTKCAM_PLATFORM_DIR)

MY_CUSTOM_BINNING_FILE_PATH := $(MTK_PATH_SOURCE)/custom/$(MY_MTK_PLATFORM)/hal/camera_flk/camera_custom_flicker.cpp
MY_SENSOR_ID_FILE_PATH := $(TOP)/device/mediatek/vendor/camera/kernel-headers/kd_imgsensor.h
MY_SENSOR_MODE_ENUM_FILE_PATH := $(TOP)/device/mediatek/vendor/camera/kernel-headers/kd_imgsensor_define_v4l2_vnd.h

ifeq ($(KERNEL_COMMON_VERSION),)
# Use v1 for default
KERNEL_COMMON_VERSION := v1
endif

MY_DRIVER_PATH := vendor/mediatek/kernel_modules/mtkcam/imgsensor/src-v4l2
MY_SOURCE_PATH_PROJECT := $(MY_DRIVER_PATH)/camera_project/$(ALPHA_PROJECT)
MY_SOURCE_PATH_PLATFORM := $(MY_DRIVER_PATH)/$(MY_MTK_PLATFORM)
MY_SOURCE_PATH_COMMON := $(MY_DRIVER_PATH)/common

MY_FLICKER_PICKER_PATH := $(MTK_PATH_SOURCE)/hardware/mtkcam-core/aaa/common/flicker/flicker_picker

ifeq ($(FLICKER_PICKER_BIN_VERSION),)
# Use v7 for default
FLICKER_PICKER_BIN_VERSION := generate_flicker_params_v7
endif

MY_FLICKER_PICKER_BIN := $(MY_FLICKER_PICKER_PATH)/$(FLICKER_PICKER_BIN_VERSION)
MY_FLICKER_PICKER_HEADER := $(MY_FLICKER_PICKER_PATH)/camera_flicker_para_template_header.txt
MY_FLICKER_PICKER_METHOD := $(MY_FLICKER_PICKER_PATH)/camera_flicker_para_template_method.txt
MY_FLICKER_GENIMGINFO := $(MY_FLICKER_PICKER_PATH)/genimginfo.py
################################################################################

my_sensor := $(subst _,,$(LOCAL_MODULE_NAME))
ifneq ($(MTK_GENERIC_HAL), yes)
intermediates := $(call local-generated-sources-dir)
else
intermediates := $(call generated-sources-dir-for,$(LOCAL_MODULE_CLASS),$(LOCAL_MODULE).$(MTKCAM_TARGET_BOARD_PLATFORM))
endif
my_imports := $(MY_SOURCE_PATH_PROJECT) $(MY_SOURCE_PATH_PLATFORM) $(MY_SOURCE_PATH_COMMON)
my_imports_wildcard := $(wildcard $(my_imports))

ifneq ($(my_imports_wildcard),)
my_imports_deps := $(shell find $(my_imports_wildcard) -name $(firstword $(subst _, ,$(LOCAL_MODULE_NAME)))*ensor.c | sort)
else
my_imports_deps :=
endif

my_gen_cfg := $(intermediates)/$(LOCAL_MODULE_NAME).conf

# set local option
$(my_gen_cfg): my_imports_deps:=$(my_imports_deps)
$(my_gen_cfg): MY_FLICKER_GENIMGINFO:=$(MY_FLICKER_GENIMGINFO)
$(my_gen_cfg): PRIVATE_CMD := python $(MY_FLICKER_GENIMGINFO) -s '$(LOCAL_MODULE_NAME)' -i '$(my_imports)' -e $(dir $(my_gen_cfg)) -p '$(intermediates)' -x '$(MY_CUSTOM_BINNING_FILE_PATH)' -y '$(MY_SENSOR_ID_FILE_PATH)' -z '$(MY_SENSOR_MODE_ENUM_FILE_PATH)'
$(my_gen_cfg): $(my_imports_deps) $(MY_FLICKER_GENIMGINFO) $(MY_CUSTOM_BINNING_FILE_PATH)
	mkdir -p $(dir $@)
	$(PRIVATE_CMD)
	touch $@

my_gen_src := $(intermediates)/camera_flicker_para_$(my_sensor).cpp

# set local option
$(my_gen_src): my_gen_cfg:=$(my_gen_cfg)
$(my_gen_src): MY_FLICKER_PICKER_BIN:=$(MY_FLICKER_PICKER_BIN)
$(my_gen_src): MY_FLICKER_PICKER_HEADER:=$(MY_FLICKER_PICKER_HEADER)
$(my_gen_src): MY_FLICKER_PICKER_METHOD:=$(MY_FLICKER_PICKER_METHOD)
$(my_gen_src): PRIVATE_CMD := ./$(MY_FLICKER_PICKER_BIN) -c $(my_gen_cfg) -d $(dir $(my_gen_src))
$(my_gen_src): my_local_path := $(LOCAL_PATH)
$(my_gen_src): my_sensor_name := $(my_sensor)
$(my_gen_src): $(my_gen_cfg) $(MY_FLICKER_PICKER_BIN) $(MY_FLICKER_PICKER_HEADER) $(MY_FLICKER_PICKER_METHOD)
	rm -f $@
	mkdir -p $(dir $@)
	if [ -f $(my_gen_cfg) ] ; then \
		$(PRIVATE_CMD) ; \
	else \
		echo "[Flicker] no sensor conf for $(my_sensor_name)" ; \
	fi
	if [ ! -f $@ ] ; \
		then cp $(my_local_path)/camera_flicker_para_$(my_sensor_name).cpp $@ ; \
		echo "[Flicker] using default parameter for $(my_sensor_name)" ; \
	else \
		echo "[Flicker] using auto-gen parameter for $(my_sensor_name)" ; \
	fi

LOCAL_GENERATED_SOURCES += $(my_gen_src)
LOCAL_SRC_FILES_EXCLUDE += $(notdir $(my_gen_src))
