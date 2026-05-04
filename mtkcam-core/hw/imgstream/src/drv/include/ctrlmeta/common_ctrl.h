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

#ifndef HW_IMGSTREAM_SRC_DRV_INCLUDE_CTRLMETA_COMMON_CTRL_H_
#define HW_IMGSTREAM_SRC_DRV_INCLUDE_CTRLMETA_COMMON_CTRL_H_

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/time.h>

#ifdef __cplusplus
#include <sstream>
#include <string>
#endif


/**********************************************************************
 * enum SecType : Buffer access permission
 *
 * Bus fabric conforms to ARM TrustZone and data protection to avoid
 * a slave can be accessed by one or more unexpected masters.
 *
 * ARM creates multiple exception state, each of which owns
 * a specific Exception Level (EL), from 1 to 3, respectively.
 * The increased exception level indicates a higher level of execution
 * privilege.
 *
 * Data protection is enforced by a MPU (Memory Protection Unit) and
 * a set of access permission between each master (domain)
 * and memory space (region). MPU ensures that only the domain with the right
 * access permission can read and/or write a corresponding region.
 *
 * Based on the aforementioned security fundamentals, we define buffer
 * access permission and memory type thereof.
 */
enum SecType {
  /**
   * Readable/Writable from EL0, EL1, EL2, Secure-EL0, Secure-EL1, EL3
   */
  mem_normal = 0,

  /**
   * Readable/Writable from EL2, Secure-EL0, Secure-EL1, EL3
   * Reference:
   * vendor/mediatek/proprietary/hardware/gralloc_extra/include/gralloc1_mtk_defs.h
   * GRALLOC1_USAGE_PROT, GRALLOC1_USAGE_PROT_*
   */
  mem_protected = 1,
  /**
   * Readable/Writable from Secure-EL0, Secure-EL1, EL3
   * Reference:
   * vendor/mediatek/proprietary/hardware/gralloc_extra/include/gralloc1_mtk_defs.h
   * GRALLOC1_USAGE_SECURE_CAMERA
   */
  mem_secure = 2
};


/**
 * enum job_thre_pr
 *
 * Definition about priority for jobs/tasks from mw
 */
enum job_thre_pr {
  job_thre_pr_high = 0,
  job_thre_pr_middle = 1,
  job_thre_pr_low = 2,
};


/**
 *  @struct mvframeinfo_t
 *  @brief common me frame information for wpe/traw/dip resizer
 *
 *  @var meF0Width           width of meF0
 *  @var meF0Height          height of meF0
 *  @var meL0Width           width of meL0
 *  @var meL0Height          height of meL0
 *  @var meConfScaleRatio    ratio of MEL0FRMW and Conf_W
 */
struct mvframeinfo_t {
  unsigned int meF0Width;
  unsigned int meF0Height;
  unsigned int meL0Width;
  unsigned int meL0Height;
  unsigned int meConfScaleRatio;
};


/**
 *  @struct p_img4o_crop_info
 *  @brief common me frame information for wpe/dip resizer
 *
 *  @var p_img4o_crop_x         crop x start point of img4o
 *  @var p_img4o_crop_y         crop y start point of img4o
 *  @var p_mg4o_crop_w         crop width of img4o
 *  @var p_img4o_crop_h         crop height of img4o
 *  @var tnrwo_scale_ratio    ratio of tnrwo
 */
struct p_img4o_crop_info {
  int p_img4o_crop_x;
  int p_img4o_crop_y;
  int p_img4o_crop_w;
  int p_img4o_crop_h;
  int tnrwo_scale_ratio;
  int dip_f0_src_w;
  int dip_f0_src_h;
};


#define STOKEN_LISTLEN 16
#define KFENCE_LISTLEN 4

enum token_type_e {
  token_none = -1,
  token_set = 0,
  token_wait = 1
};

enum fence_type_e {
  fence_none = -1,
  fence_notify = 0,
  fence_wait = 1
};

/**
 *  @struct stoken_t
 *  @brief sw token structure
 *
 *  @var type         token type: set or wait
 *  @var token_key    sw token key, would be translated to gce token id
 */
struct stoken_t {
  enum token_type_e type;
  uint32_t token_key; /*stating from 1*/
};

struct sfence_t {
  int32_t type;
  int32_t fence_fd;
};


/**
 *  @struct common_ctrl_v1
 *  @brief common part in ctrl meta structure
 *
 *  @var nddfp              ndd dump file path
 *  @var needDump           indicating need to dump ndd or not
 *  @var timestamp          special time tag for matching dumped ndd data
 *  @var frame_no           Frame number in a specific enqueued request from mw
 *  @var request_fd         Enqueued request fd in v4l2 kernel framework
 *  @var unique_key         Enqueued request number from mw
 *  @var frm_owner          indicating the enqued sub-frame belongs to which user
 *  @var is_timeshared      the enqued sub-frame is time shared or not
 *  @var priority           the job priority about the sub-frame, refer enum job_thre_pr
 *  @var is_secureFrm       the sub-frame is secure type or not
 *  @var is_early_cb        the sub-frame needs early cb or not
 *  @var fps                requested fps
 *  @var mvinfo             motion vector information in the sub-frame
 *  @var is_lowlatency      the sub-frame is low-latency usage or not
 *  @var sync_next          need to sync with next frames in same package or not
 *  @var sync_prev          need to sync with previous frames in same package or not
 *  @var syncid             specific sync-id for cam & img sync under low-latency case
 *  @var stage              debug message. indicate which sw stage the sib-frame in package is
 */
struct common_ctrl_v1 {
  char nddfp[512];
  int needDump; /* need bit-true dump or not */
  unsigned int timestamp;
  /*above is for bit-true dump*/
  int frame_no;
  int request_fd;
  int unique_key;
  uint64_t frm_owner;
  uint64_t imgstm_inst;
  int is_timeshared; /* 0: normal, 1: vss */
  int priority;      /*multiple priority usage*/
  bool is_secureFrm;
  bool is_early_cb;
  unsigned int fps;
  struct mvframeinfo_t mvinfo;        /*motion vector frame info from me*/
  struct p_img4o_crop_info img4o_crp;
  bool is_lowlatency;
  bool sync_next;
  bool sync_prev;
  int syncid;
  int stage;
  struct timeval enquetime;
  bool is_capture;
  bool stoken_en;
  int stoken_num;
  struct stoken_t stoken[STOKEN_LISTLEN];
  uint8_t kfence_en;
  uint32_t kfence_num;
  struct sfence_t kfence[KFENCE_LISTLEN];
};

#ifdef __cplusplus
static inline std::string toString(const common_ctrl_v1& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .unique_key=" << o.unique_key;  // request_no
  oss << " .frame_no=" << o.frame_no;
  oss << " .request_fd=" << o.request_fd;

  oss << std::hex;
  oss << " .timestamp=" << o.timestamp;
  oss << " .frm_owner=" << o.frm_owner;
  oss << " .imgstm_inst=" << o.imgstm_inst;
  oss << std::dec;

  if (o.needDump)
    oss << " .needDump=Y";
  if (o.is_capture)
    oss << " .is_capture=Y";
  if (o.is_secureFrm)
    oss << " .is_secureFrm=Y";
  if (o.is_early_cb)
    oss << " .is_early_cb=Y";
  if (o.fps)
    oss << " .fps=" << o.fps;
  if (o.stage)
    oss << " .stage=" << o.stage;

  oss << " }";
  return oss.str();
}
#endif


#endif  // HW_IMGSTREAM_SRC_DRV_INCLUDE_CTRLMETA_COMMON_CTRL_H_
