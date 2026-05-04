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

#ifndef HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_DIP_META_H_
#define HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_DIP_META_H_

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>

enum EStreamTag {
  EStreamTag_Normal = 0,
  EStreamTag_Bokeh,
  EStreamTag_FM,
  EStreamTag_total
};

enum Img_Multi_Scale_Ratio {
  Img_Multi_Scale_Down4,
  Img_Multi_Scale_Down2,
  Img_Multi_Scale_Max
};

enum dip_resize_ratio {
  dip_resize_anyratio,
  dip_resize_down4,
  dip_resize_down2,
  dip_resize_down42,
  dip_resize_down8,
  dip_resize_down16,
  dip_resiz_max
};

enum IMG2O_BUF_TYPE {
    IMG2O_BUF_IMG,
    IMG2O_BUF_ME
};

struct dip_ctrl {
  enum EStreamTag streamtag;
  bool is_p_img4o_crop_info_exist;

  struct multiframe_info {
    unsigned int frameidx;
    unsigned int frametotal;
  } multiframe_info;

  struct multiscale_info {
    enum Img_Multi_Scale_Ratio scaleratio;
    unsigned int scaleidx;
    unsigned int scaletotal;
  } multiscale_info;

  struct fm_info {
    int height;
    int width;
    int sr_type;
    int offset_x;
    int offset_y;
    int res_th;
    int sad_th;
    int min_ratio;
  } fm_info;

  struct bokeh_rz {
    int srz_id;
    enum dip_resize_ratio rszratio;
    unsigned int in_w;
    unsigned int in_h;
    unsigned int out_w;
    unsigned int out_h;
    unsigned int crop_x;
    unsigned int crop_y;
    unsigned int crop_float_x;
    unsigned int crop_float_y;
    unsigned int crop_w;
    unsigned int crop_h;
  } bokeh_rz;

  unsigned int costlevel;

  struct img2o_buf_type {
    enum IMG2O_BUF_TYPE mBufType;
  } img2o_buf_type;
};

#endif  // HW_IMGSTREAM_SRC_DRV_COMMON_7SP_INCLUDE_CTRLMETA_DIP_META_H_
