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

#include <linux/types.h>
#include <linux/media.h>
#include <linux/v4l2-mediabus.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <errno.h>
#include <vector>

#include "include/sensor-entity_test.h"
#include "kernel-headers/kd_imgsensor_define_v4l2_vnd.h"
#include "kernel-headers/imgsensor-user_vnd.h"

static std::vector<struct sensor_entity_info> sensor_list;
static std::vector<struct subdev_entity_info> subdev_list;

static int search_media(struct media_device_info *dev_info) {
    int i, fd;
    MUINT8 ret = 0;
    char devpath[MEDIA_DEVPATH_MAXSIZE];
    void* pret = NULL;

    fd = -1;

    /* find target media device */
    for (i = 0; i < MEDIA_DEVPATH_MAXCNT; i++) {
        if (snprintf(devpath, sizeof(devpath), "/dev/media%d", i) < 0) {
            return fd;
        }

        fd = open(devpath, O_RDWR);
        if (fd < 0)
            continue;
        pret = reinterpret_cast<void*>(
            memset(dev_info, 0, sizeof(*dev_info)));
        if (pret == NULL) {
            ret |= 1;
            printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
        }
        ret |= ioctl(fd, MEDIA_IOC_DEVICE_INFO, dev_info);
        if (ret != 0) {
            printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
            ret |= close(fd);
            fd = -1;
            continue;
        }
        if (!strcmp(dev_info->driver, MEDIA_DRVNAME)) {
            break;
        }
        ret |= close(fd);
        if (ret != 0) {
            printf("debug---[%s] close(fd) fail, line=%d\n",
                   __func__, __LINE__);
        }
        fd = -1;

        if (ret != 0) {
            printf("some thing wrong during search media %d\n", i);
            ret = 0;
        }
    }

    return fd;
}

static int get_devpath_by_sysfs(int major, int minor,
        char *devpath, int devpath_maxsize) {
    int ret;
    char sysname[32];
    char target[256];
    char *p = NULL;

    if (snprintf(sysname, sizeof(sysname),
        "/sys/dev/char/%u:%u", major, minor) < 0) {
        return -1;
    }

    ret = readlink(sysname, target, sizeof(target) - 1);
    if (ret >= 0 && ret < 256) {
        target[(unsigned int)ret] = '\0';
        p = strrchr(target, '/');
    }
    if (p != NULL) {
        if (snprintf(devpath, devpath_maxsize, "/dev/%s", p + 1) < 0) {
            return -1;
        }
    }

    return 0;
}

static int get_drv_info(struct sensor_entity_info *info) {
    int fd;
    MUINT8 ret = 0;

    fd = open(info->devpath, O_RDWR);
    if (fd < 0)
        return -ENODEV;

    ret |= ioctl(fd, VIDIOC_MTK_G_SENSOR_INFO, &info->drv_info);
    if (ret != 0) {
        printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
        ret = 0;
    }
    ret |= close(fd);
    if (ret != 0) {
        printf("debug---[%s] close(fd) fail, line=%d\n", __func__, __LINE__);
        ret = 0;
    }

    return ret;
}

static int add_sensor_info(int fd, struct media_entity_desc *desc) {
    MUINT8 ret = 0;
    void* pret = NULL;
    struct sensor_entity_info info;
    struct media_links_enum links_enum;


    pret = reinterpret_cast<void*>(
        memset(&info, 0, sizeof(sensor_entity_info)));
    if (pret == NULL) {
        printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
        ret |= 1;
        return ret;
    }
    ret |= get_devpath_by_sysfs(desc->v4l.major, desc->v4l.minor,
            info.devpath, sizeof(info.devpath));
    if (ret) {
        printf("debug---[%s] get_devpath fail, line=%d\n",
               __func__, __LINE__);
        return ret;
    }

    ret |= get_drv_info(&info);
    if (ret) {
        printf("debug---[%s] get_drv_info fail, line=%d\n", __func__, __LINE__);
        return ret;
    }

    if (sscanf(desc->name, SENSOR_ENTITY_NAME_PREFIX"%d", &info.idx) != 1) {
        printf("debug---[%s] sscanf fail, line=%d\n", __func__, __LINE__);
        return -EFAULT;
    }

    info.entity_id = desc->id;
    info.num_of_pads = desc->pads;
    info.num_of_links = desc->links;
    info.pads = new struct media_pad_desc[desc->pads];
    info.links = new struct media_link_desc[desc->links];

    if (!info.pads || !info.links) {
        if (info.pads) {
            delete [] info.pads;
        }
        if (info.links) {
            delete [] info.links;
        }
        return -ENOMEM;
    }

    links_enum.entity = info.entity_id;
    links_enum.pads = info.pads;
    links_enum.links = info.links;
    if (sizeof(desc->name) < sizeof(info.entname)) {
        pret = reinterpret_cast<void*>(
            memcpy(info.entname, desc->name, sizeof(desc->name)));
        if (pret == NULL) {
            printf("debug---[%s] memcpy fail, line=%d\n", __func__, __LINE__);
            ret |= 1;
        }
    }

    ret |= ioctl(fd, MEDIA_IOC_ENUM_LINKS, &links_enum);
    if (ret) {
        printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
        if (info.pads) {
            delete [] info.pads;
        }
        if (info.links) {
            delete [] info.links;
        }
        return ret;
    }

    sensor_list.push_back(info);

    return ret;
}

static int add_subdev_info(struct media_entity_desc *desc) {
    MUINT8 ret = 0;
    struct subdev_entity_info info;
    void* pret = NULL;
    pret = reinterpret_cast<void*>(
        memset(&info, 0, sizeof(subdev_entity_info)));
    if (pret == NULL) {
        printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
        ret = 1;
        return ret;
    }
    ret = get_devpath_by_sysfs(desc->v4l.major, desc->v4l.minor,
            info.devpath, sizeof(info.devpath));
    if (ret) {
        printf("debug---[%s] get_devpath fail, line=%d\n",
               __func__, __LINE__);
        return ret;
    }

    info.entity_id = desc->id;
    info.num_of_pads = desc->pads;
    info.num_of_links = desc->links;
    if (sizeof(desc->name) < sizeof(32UL)) {
        pret = reinterpret_cast<void*>(
            memcpy(info.entname, desc->name, sizeof(desc->name)));
        if (pret == NULL) {
            printf("debug---[%s] memcpy fail, line=%d\n", __func__, __LINE__);
            ret = 1;
            return ret;
        }
        printf("debug---[%s] entname = %s\n", __func__, info.entname);
    }

    subdev_list.push_back(info);

    return ret;
}

static int init_sensor_list(void) {
    int fd, id;
    MUINT8 ret = 0;
    void* pret = NULL;
    struct media_entity_desc desc;
    struct media_device_info dev_info;

    fd = search_media(&dev_info);
    if (fd < 0) {
        printf("debug---[%s] search_media fail, line=%d\n",
               __func__, __LINE__);
        return -1;
    }

    for (id = 0; ; id = desc.id) {
        ret = 0;
        pret = reinterpret_cast<void*>(memset(&desc, 0, sizeof(desc)));
        if (pret == NULL) {
            printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
            ret = 1;
        }
        desc.id = id | MEDIA_ENT_ID_FLAG_NEXT;
        ret = ioctl(fd, MEDIA_IOC_ENUM_ENTITIES, &desc);
        if (ret != 0) {
            printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
            break;
        }
        if (desc.type == MEDIA_ENT_T_V4L2_SUBDEV_SENSOR) {
            ret |= add_sensor_info(fd, &desc);
            if (ret) {
                printf("debug---[%s] add_sensor_info fail, line=%d\n",
                       __func__, __LINE__);
                ret |= close(fd);
                return ret;
            }
        } else if (desc.type == MEDIA_ENT_T_V4L2_SUBDEV) {
            ret |= add_subdev_info(&desc);
            if (ret) {
                printf("debug---[%s] add_subdev_info fail, line=%d\n",
                       __func__, __LINE__);
                ret |= close(fd);
                return ret;
            }
        }
    }


    if (close(fd) != 0) {
        printf("debug---[%s] close(fd) fail, line=%d\n", __func__, __LINE__);
    }

    return ret;
}

const std::vector<struct sensor_entity_info>* sensor_entity_get_list() {
    if (sensor_list.empty())
        init_sensor_list();

    return &sensor_list;
}

const struct sensor_entity_info* sensor_entity_get_info_by_idx(int idx) {
    unsigned int i;

    if (sensor_list.empty())
        init_sensor_list();

    for (i = 0; i < sensor_list.size(); i++) {
        if (sensor_list[i].idx == idx) {
            return &sensor_list[i];
        }
    }

    return NULL;
}

const struct subdev_entity_info* get_seninf_info_by_sensor_idx(
        int sensor_idx) {
    const struct sensor_entity_info *info;

    info = sensor_entity_get_info_by_idx(sensor_idx);
    if (!info)
        return NULL;

    return sensor_entity_get_subdev_info_by_id(info->links[0].sink.entity);
}

const struct subdev_entity_info* sensor_entity_get_subdev_info_by_id(__u32 id) {
    unsigned int i;

    for (i = 0; i < subdev_list.size(); i++) {
        if (subdev_list[i].entity_id == id) {
            return &subdev_list[i];
        }
    }

    return NULL;
}

const struct subdev_entity_info* sensor_entity_get_seninf_info(void) {
    unsigned int i;

    for (i = 0; i < subdev_list.size(); i++) {
        printf("debug---[%s] entname = %s\n", __func__, subdev_list[i].entname);
        if (strcmp("seninf-0", subdev_list[i].entname) == 0) {
            printf(
                "[%s] entname = %s ok\n", __func__, subdev_list[i].entname);
            return &subdev_list[i];
        }
    }
    return NULL;
}

int sensor_entity_setup_link(struct media_link_desc *argp) {
    int fd;
    MUINT8 ret = 0;
    struct media_device_info dev_info;

    fd = search_media(&dev_info);
    if (fd < 0) {
        ret = 1;
        printf("debug---[%s] search_media(&dev_info) fail, line=%d\n",
               __func__, __LINE__);
        return ret;
    }

    ret |= ioctl(fd, MEDIA_IOC_SETUP_LINK, argp);
    if (ret != 0) {
        printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
    }
    ret |= close(fd);
    if (ret != 0) {
        printf("debug---[%s] close(fd) fail, line=%d\n", __func__, __LINE__);
    }
    return ret;
}

int subdev_enum_formats(const char *devpath,
        __u32 pad, std::vector<struct subdev_format_info> &fmts) {
    int fd;
    MUINT8 ret = 0;
    void* pret = NULL;
    struct v4l2_subdev_mbus_code_enum mc;
    struct v4l2_subdev_frame_size_enum fz;
    struct v4l2_subdev_frame_interval_enum fi;
    struct subdev_format_info fmt;

    fd = ::open(devpath, O_RDWR);
    if (fd < 0) {
        ret = -ENODEV;
        return ret;
    }

    pret = reinterpret_cast<void*>(::memset(&mc, 0, sizeof(mc)));
    if (pret == NULL) {
        printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
        ret |= 1;
    }
    mc.pad = pad;
    mc.which = V4L2_SUBDEV_FORMAT_TRY;

    while (!::ioctl(fd, VIDIOC_SUBDEV_ENUM_MBUS_CODE, &mc)) {
        pret = reinterpret_cast<void*>(::memset(&fz, 0, sizeof(fz)));
        if (pret == NULL) {
            ret |= 1;
            printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
        }
        fz.pad = pad;
        fz.which = V4L2_SUBDEV_FORMAT_TRY;
        fz.code = mc.code;

        while (!::ioctl(fd, VIDIOC_SUBDEV_ENUM_FRAME_SIZE, &fz)) {
            pret = reinterpret_cast<void*>(::memset(&fi, 0, sizeof(fi)));
            if (pret == NULL) {
                ret |= 1;
                printf("debug---[%s] memset fail, line=%d\n",
                       __func__, __LINE__);
            }
            fi.pad = pad;
            fi.code = mc.code;
            fi.width = fz.min_width;
            fi.height = fz.min_height;

            while (!::ioctl(fd, VIDIOC_SUBDEV_ENUM_FRAME_INTERVAL, &fi)) {
                fmt.mbus_code = fi.code;
                fmt.width = fi.width;
                fmt.height = fi.height;
                fmt.fps_d = fi.interval.numerator;
                fmt.fps_n = fi.interval.denominator;
                fmts.push_back(fmt);
                fi.index++;
            }
            fz.index++;
        }
        mc.index++;
    }

    ret |= ::close(fd);
    if (ret != 0) {
        printf("debug---[%s] close(fd) fail, line=%d\n", __func__, __LINE__);
    }

    return ret;
}

int subdev_get_format(const char *devpath,
        __u32 pad, struct subdev_format_info *fmt) {
    int fd;
    MUINT8 ret = 0;
    struct v4l2_subdev_frame_interval fi;
    struct v4l2_subdev_format sf;
    void* pret = NULL;

    fd = ::open(devpath, O_RDWR);
    if (fd < 0)
        return -ENODEV;

    pret = reinterpret_cast<void*>(::memset(fmt, 0, sizeof(*fmt)));
    if (pret == NULL) {
        ret |= 1;
        printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
    }

    pret = reinterpret_cast<void*>(::memset(&sf, 0, sizeof(sf)));
    if (pret == NULL) {
        ret |= 1;
        printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
    }

    sf.pad = pad;
    sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
    ret = ::ioctl(fd, VIDIOC_SUBDEV_G_FMT, &sf);
    if (!ret) {
        fmt->width = sf.format.width;
        fmt->height = sf.format.height;
        fmt->mbus_code = sf.format.code;
    } else {
        printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
    }

    pret = reinterpret_cast<void*>(::memset(&fi, 0, sizeof(fi)));
    if (pret == NULL) {
        ret |= 1;
        printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
    }

    fi.pad = pad;
    ret = ::ioctl(fd, VIDIOC_SUBDEV_G_FRAME_INTERVAL, &fi);
    if (!ret) {
        fmt->fps_n = fi.interval.denominator;
        fmt->fps_d = fi.interval.numerator;
    } else {
        printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
    }

    ret = ::close(fd);
    if (ret != 0) {
        printf("debug---[%s] close(fd) fail, line=%d\n", __func__, __LINE__);
    }


    return ret;
}
int subdev_set_format(const char *devpath,
        __u32 pad, struct subdev_format_info *fmt) {
    int fd;
    MUINT8 ret = 0;
    void* pret = NULL;

    fd = ::open(devpath, O_RDWR);
    if (fd < 0)
        return -ENODEV;

    if (fmt->width && fmt->height) {
        struct v4l2_subdev_format sf;
        pret = reinterpret_cast<void*>(::memset(&sf, 0, sizeof(sf)));
        if (pret == NULL) {
            ret |= 1;
            printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
        }
        sf.pad = pad;
        sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        sf.format.width = fmt->width;
        sf.format.height = fmt->height;
        sf.format.code = fmt->mbus_code;
        ret = ::ioctl(fd, VIDIOC_SUBDEV_S_FMT, &sf);
        if (ret) {
            printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
            ret |= ::close(fd);
            return ret;
        }
    }

    if (fmt->fps_n && fmt->fps_d) {
        struct v4l2_subdev_frame_interval fi;
        pret = reinterpret_cast<void*>(::memset(&fi, 0, sizeof(fi)));
        if (pret == NULL) {
            ret |= 1;
            printf("debug---[%s] memset fail, line=%d\n", __func__, __LINE__);
        }
        fi.pad = pad;
        fi.interval.numerator = fmt->fps_d;
        fi.interval.denominator = fmt->fps_n;
        ret = ::ioctl(fd, VIDIOC_SUBDEV_S_FRAME_INTERVAL, &fi);
        if (ret) {
            printf("debug---[%s] ioctl fail, line=%d\n", __func__, __LINE__);
            ret |= ::close(fd);
            return ret;
        }
    }

    ret |=::close(fd);
    if (ret != 0) {
        printf("debug---[%s] close(fd) fail, line=%d\n", __func__, __LINE__);
    }

    return ret;
}

