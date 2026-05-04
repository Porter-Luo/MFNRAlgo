/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef HW_IMGSTREAM_SRC_MAIN_1_0_IMGSYS_DAEMON_H_
#define HW_IMGSTREAM_SRC_MAIN_1_0_IMGSYS_DAEMON_H_

#include <inttypes.h>

#ifdef __cplusplus
#include <sstream>
#include <string>
#endif


typedef struct imgsys_daemon_debug_callback {
  /**
   *  Dump the current state.
   *
   *  @params title A null-terminated user-specifying string.
   *  @params where Where to dump.
   *          (-1: all, 0: auto, 1: file first, 2: log only)
   */
  void    (*dump_state)(const char* title, int where);

  /**
   *  Modify the procedure when timeout.
   *
   *  @params mask A mask controls what to do when timeout.
   *          (1UL << 0): output logs.
   *          (1UL << 1): dump state.
   *          (1UL << 2): notify callback.
   *          (1UL << 3): trigger aee.
   *          (1UL << 4): kill process.
   */
  void    (*modify_timeout_procedure)(int64_t mask);

  /* reserved for future use */
  void*   reserved[6];
} imgsys_daemon_debug_callback_t;


#ifdef __cplusplus
static inline std::string toString(const imgsys_daemon_debug_callback_t& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .dump_state="
      << reinterpret_cast<void*>(o.dump_state);
  oss << " .modify_timeout_procedure="
      << reinterpret_cast<void*>(o.modify_timeout_procedure);
  oss << " }";
  return oss.str();
}
#endif


/**
 *  @imgsys_daemon_descbuf
 *
 *  @var fd               heap fd
 *  @var offset           offset in bytes
 *  @var bufva            buffer va (= heap base va + offset)
 *  @var bufsize          buffer size in bytes (e.g. >= sizeof(struct singlenode_desc_norm))
 */
typedef struct imgsys_daemon_descbuf {
  int32_t   fd;
  uint32_t  offset;
  uint64_t  bufva;
  uint32_t  bufsize;
} imgsys_daemon_descbuf_t;


#ifdef __cplusplus
static inline std::string toString(const imgsys_daemon_descbuf_t& o) {
  std::ostringstream oss;
  oss << "{"
      << " .fd=" << o.fd
      << std::hex
      << " .offset=0x" << o.offset
      << " .bufva=0x" << o.bufva
      << " .bufsize=0x" << o.bufsize
      << " }";
  return oss.str();
}
#endif


/**
 *  @imgsys_daemon_register_buf_fd_params
 *
 *  @var action           0: to register fd
 *                        1: to deregister fd
 *  @var fd               the file descriptor to register or deregister.
 */
typedef struct imgsys_daemon_register_buf_fd_params {
  int32_t   action;
  int32_t   fd;
} imgsys_daemon_register_buf_fd_params_t;


#ifdef __cplusplus
static inline std::string
toString(const imgsys_daemon_register_buf_fd_params_t& o) {
  std::ostringstream oss;
  oss << "{"
      << " .action=" << o.action
      << " .fd=" << o.fd
      << " }";
  return oss.str();
}
#endif


typedef struct imgsys_daemon_module {
  /* sizeof(struct imgsys_daemon_module) */
  uint32_t sizeof_struct;

  /* sizeof(struct imgsys_daemon_descbuf) */
  uint32_t sizeof_descbuf;

  /**
   * API version
   *
   * 31 ~ 16: major version
   * 15 ~  0: minor version
   */
  uint32_t version;

  /* reserved for future use */
  uint32_t reserved0[3];

  void    (*set_debug_callback)(const imgsys_daemon_debug_callback_t* cbs,
                                int size);
  int     (*start)();
  int     (*stop)();
  void    (*clear_token)(uint64_t owner, uint64_t imgstm_inst);
  void    (*notify_timeout)();

  /**
   * Queue a request to imgsys daemon (in form of struct singlenode_desc_norm).
   */
  void    (*queue_request)(const imgsys_daemon_descbuf_t*);

  /**
   * Queue a request to imgsys daemon (in form of struct singlenode_desc).
   */
  void    (*queue_smvr_request)(const imgsys_daemon_descbuf_t*);

  /**
   * Register or deregister a buffer file descriptor.
   */
  void    (*register_buf_fd)(const imgsys_daemon_register_buf_fd_params_t*);

  /* reserved for future use */
  void*   reserved1[5];
} imgsys_daemon_module_t;


#ifdef __cplusplus
static inline std::string toString(const imgsys_daemon_module_t& o) {
  std::ostringstream oss;
  oss << "{"
      << " .sizeof_struct=" << o.sizeof_struct
      << " .sizeof_descbuf=" << o.sizeof_descbuf
      << " .version=" << std::hex << o.version;

  oss << " .set_debug_callback="
      << reinterpret_cast<void*>(o.set_debug_callback);
  oss << " .start="
      << reinterpret_cast<void*>(o.start);
  oss << " .stop="
      << reinterpret_cast<void*>(o.stop);
  oss << " .clear_token="
      << reinterpret_cast<void*>(o.clear_token);
  oss << " .notify_timeout="
      << reinterpret_cast<void*>(o.notify_timeout);
  oss << " .queue_request="
      << reinterpret_cast<void*>(o.queue_request);
  oss << " .queue_smvr_request="
      << reinterpret_cast<void*>(o.queue_smvr_request);

  oss << " }";
  return oss.str();
}
#endif


/**
 * Name of the imgsys_daemon_module
 */
#define HAL_MODULE_INFO_SYM         IMGSYSDAEMON
/**
 * Name of the imgsys_daemon_module as a string
 */
#define HAL_MODULE_INFO_SYM_AS_STR  "IMGSYSDAEMON"


#endif  // HW_IMGSTREAM_SRC_MAIN_1_0_IMGSYS_DAEMON_H_
