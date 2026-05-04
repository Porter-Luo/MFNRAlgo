/*
 * Copyright (C) 2020 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_SENSOR_SAL_MGR_MC_V4L2_TEST_ION_BUFFER_H_
#define HW_SENSOR_SAL_MGR_MC_V4L2_TEST_ION_BUFFER_H_

struct ion_info {
  int ion_drv;
  int ion_handle;   // for legacy ion
  int ion_heap_id;  // for aosp ion
};

int ion_init(struct ion_info& info);
int ion_alloc(struct ion_info& info, int& buf_fd, void*& va, int size);
int ion_free(struct ion_info& info, int& buf_fd, void* va, int size);
int ion_uninit(struct ion_info& info);

#endif  // HW_SENSOR_SAL_MGR_MC_V4L2_TEST_ION_BUFFER_H_
