# Copyright (C) 2008 The Android Open Source Project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

ifneq ($(strip $(MTK_EMULATOR_SUPPORT)),yes)
ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt8195 mt6983 mt6879 mt6895 mt6985 mt6886))
include $(call all-named-subdir-makefiles,isp_70)
else ifneq (,$(filter $(strip $(MTKCAM_TARGET_BOARD_PLATFORM)), mt6897 mt6989 mt6878))
include $(call all-named-subdir-makefiles,isp_7sp)
else
include $(call all-named-subdir-makefiles,isp_6s)
endif
endif
