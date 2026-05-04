// Copyright (c) 2020 MediaTek Inc.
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

#ifndef HW_SENSOR_TEST_INCLUDE_SENSOR_ENTITY_TEST_H_
#define HW_SENSOR_TEST_INCLUDE_SENSOR_ENTITY_TEST_H_

#include <linux/media.h>
#include <vector>

#include "kernel-headers/imgsensor-user_vnd.h"

#define MEDIA_DRVNAME "mtk-cam"
#define MEDIA_DEVPATH_MAXSIZE 32
#define MEDIA_DEVPATH_MAXCNT 10

#define SENSOR_DEVPATH_MAXSIZE 64
#define SENSOR_DRVNAME_MAXSIZE 64
#define SENSOR_ENTNAME_MAXSIZE 64
#define SENSOR_ENTITY_NAME_PREFIX "sensor"

#define SUBDEV_DEVPATH_MAXSIZE 64
#define SUBDEV_ENTNAME_MAXSIZE 64

struct sensor_entity_info {
    int idx;
    __u32 entity_id;
    __u16 num_of_pads;
    __u16 num_of_links;
    struct media_pad_desc *pads;
    struct media_link_desc *links;
    char devpath[SENSOR_DEVPATH_MAXSIZE];
    char entname[SENSOR_ENTNAME_MAXSIZE];
    struct mtk_sensor_info drv_info;
};

struct subdev_entity_info {
    __u32 entity_id;
    __u16 num_of_pads;
    __u16 num_of_links;
    char devpath[SUBDEV_DEVPATH_MAXSIZE];
    char entname[SUBDEV_ENTNAME_MAXSIZE];
};

struct subdev_format_info {
    __u32 mbus_code;
    __u32 width;
    __u32 height;
    __u32 fps_n;
    __u32 fps_d;
};

const std::vector<struct sensor_entity_info>* sensor_entity_get_list();
const struct sensor_entity_info* sensor_entity_get_info_by_idx(int idx);
const struct subdev_entity_info* get_seninf_info_by_sensor_idx(int sensor_idx);
const struct subdev_entity_info* sensor_entity_get_subdev_info_by_id(__u32 id);
int sensor_entity_setup_link(struct media_link_desc *desc);

int subdev_enum_formats(const char *devpath,
        __u32 pad, std::vector<struct subdev_format_info> &fmts);
int subdev_get_format(const char *devpath,
        __u32 pad, struct subdev_format_info *fmt);
int subdev_set_format(const char *devpath,
        __u32 pad, struct subdev_format_info *fmt);
const struct subdev_entity_info* sensor_entity_get_seninf_info(void);

#endif  // HW_SENSOR_TEST_INCLUDE_SENSOR_ENTITY_TEST_H_
