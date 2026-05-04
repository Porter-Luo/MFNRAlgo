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

#define LOG_TAG "mtkv4l2_ut"

#include "v4l2_test/ion_buffer.h"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/mman.h>  // mmap
#include <unistd.h>

#include "CommonUtilMacros.h"
#include "ion/ion.h"  // android ion: system/core
#define USING_LEGACY_ION 1
#if USING_LEGACY_ION
// mtk's
#include <ion.h>  // vendor/mediatek/proprietary/external/libion_mtk
#include <mt_iommu_port.h>
#include "linux/ion_drv.h"  // device/...
#include "linux/mtk_ion.h"  // device/...
#else
#include "ion/ion_4.12.h"
#endif

// TODO(MTK): define a meaningful MOD name
CAM_ULOG_DECLARE_MODULE_ID(MOD_DRV_COMMON)

int ion_init(struct ion_info& info) {
  int heap_cnt, buffer_fd;
  int i, ret;
  int ion_drv;

  ion_drv = ion_open();
  if (ion_drv < 0) {
    LOGE("failed at ion_open(), errno: %d(%s)", errno, strerror(errno));
    return -1;
  }
  info.ion_drv = ion_drv;

  if (USING_LEGACY_ION && !ion_is_legacy(ion_drv)) {
    LOGE("ion version mismatch");
    return -1;
  }
#if !USING_LEGACY_ION
  struct ion_heap_data*
      heap_data; /* include by ion_4.12.h or linux/ion_4.19.h */
  int ion_heap_id;

  /* query the number of heaps ion driver can support */
  ret = ion_query_heap_cnt(ion_drv, &heap_cnt);
  if (ret < 0) {
    close(ion_drv);
    LOGE("ion_query_heap_cnt Failed\n");
    return -1;
  }

  heap_data =
      reinterpret_cast<ion_heap_data*> malloc(heap_cnt * sizeof(*heap_data));
  ret = ion_query_get_heaps(ion_drv, heap_cnt, heap_data);
  if (ret < 0) {
    LOGE("ion_query_get_heaps Failed\n");
    goto err_query;
  }

  for (i = 0; i < heap_cnt; i++) {
    if (strcmp(heap_data[i].name, "ion_system_heap") == 0) {
      ion_heap_id = heap_data[i].heap_id;
      LOGD("ion heap id:%d\n", ion_heap_id);
      break;
    }
  }

  if (i >= heap_cnt) {
    LOGE("get_ion_heap_id Failed\n");
    goto err_query;
  }
  info.ion_heap_id = ion_heap_id;
err_query:
  free(heap_data);
#endif
  LOGD("open: ion_drv = %d, is legacy %d", ion_drv, ion_is_legacy(ion_drv));

  return 0;
}

int ion_alloc(struct ion_info& info, int& buf_fd, void*& va, int size) {
  int i;
  int ret;
  int prot = PROT_READ | PROT_WRITE;
  int map_flags = MAP_SHARED;
  int ion_drv = info.ion_drv;

#if USING_LEGACY_ION
  ion_user_handle_t ion_handle;

  ret = ion_alloc(ion_drv, size,
                  0,  // alignment
                  ION_HEAP_MULTIMEDIA_MASK,
                  0,  // ION_FLAG_CACHED_NEEDS_SYNC,
                  &ion_handle);
  if (ret) {
    LOGE("ion_alloc failed: %s", strerror(ret));
    return ret;
  }

  // to get buf fd
  ret = ion_share(ion_drv, ion_handle, &buf_fd);
  if (ret) {
    LOGE("ion_share failed: %s", strerror(ret));
    return ret;
  }

  // mtk ion
  va = (unsigned char*)ion_mmap(ion_drv, NULL, /* addr */
                                size, PROT_READ | PROT_WRITE, MAP_SHARED,
                                buf_fd, 0 /* offset */);
  if (va == MAP_FAILED) {
    LOGE("ion_mmap failed: %s", strerror(errno));
    return -errno;
  }
  info.ion_handle = ion_handle;
  // todo
  // use ion_custom_ioctl(ION_CMD_MULTIMEDIA) to set eModuleID
  // "M4U_PORT_L16_CAM_IMGO_R1" for M4U defined in mt_iommu_port.h use
  // ion_custom_ioctl(ION_CMD_SYSTEM) to get phy addr
#else
  int ion_heap_id;
  /* int ion_alloc_fd(int fd, size_t len, size_t align, unsigned int heap_mask,
   * unsigned int flags, int* handle_fd) */
  // int ion_prot_flags = pInfo->useNoncache ? 0 : (ION_FLAG_CACHED |
  // ION_FLAG_CACHED_NEEDS_SYNC); ret = ion_alloc_fd(ionFd, size, 0,
  // 1<<ion_heap_id, 0, &handle_fd);
  ret = ion_alloc_fd(ion_drv, size, 16, 1 << ion_heap_id, 0, &buf_fd);
  if (ret < 0) {
    LOGE("ion_alloc_fd fail:%d heap_id_mask:%d\n", ret, 1 << buf_fd);
    return ret;
  }
  va = mmap(NULL, size, prot, map_flags, buf_fd, 0);
  if (va == MAP_FAILED) {
    LOGE("mmap failed: %s", strerror(errno));
    return -errno;
  }
  info.ion_heap_id = ion_heap_id;
  info.ion_drv = ion_drv;
#endif
  return 0;
}

int ion_free(struct ion_info& info, int& buf_fd, void* va, int size) {
  int ret = 0;
  int ion_drv = info.ion_drv;

#if USING_LEGACY_ION
  ret = ion_munmap(ion_drv, va, size);
  if (ret < 0)
    LOGE("ion_munmap failed: %s", strerror(ret));

  ret = ion_share_close(ion_drv, buf_fd);  // actually, just close(...)
  if (ret < 0)
    LOGE("ion_share_close failed: %s", strerror(ret));
#else
  munmap(va, size);
  LOGD("Free va:0%x\n", va);
#endif
  return ret;
}

int ion_uninit(struct ion_info& info) {
  int ret = 0;
  int ion_drv = info.ion_drv;

#if USING_LEGACY_ION
  int ion_handle = info.ion_handle;

  ret = ion_free(ion_drv, ion_handle);
  if (ret < 0)
    LOGE("ion_free failed: %s", strerror(ret));
#else
  ion_close(ion_drv);
#endif
  return ret;
}
