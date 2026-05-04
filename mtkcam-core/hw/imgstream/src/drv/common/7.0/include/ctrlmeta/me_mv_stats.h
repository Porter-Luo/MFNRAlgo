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

#ifndef HW_IMGSTREAM_SRC_DRV_COMMON_7_0_INCLUDE_CTRLMETA_ME_MV_STATS_H_
#define HW_IMGSTREAM_SRC_DRV_COMMON_7_0_INCLUDE_CTRLMETA_ME_MV_STATS_H_


/**
 * struct mtk_img_uapi_meta_hw_buf
 *
 * @offset: buffer's start offset from the meta buffer's start
 * @size: The size of the buffer
 *
 * Some meta buffer may be written by hardware
 * and is variable size. We use the strcut to descibes the sub-bufs which are
 * written by statistic hardwares.
 */
struct mtk_img_me_mv_hw_buf {
    __u32 offset;
    __u32 size;
};

/**
 * struct mtk_img_me_rmv_status -
 *
 * @me_fst_buf: The buffer for me frame status statistic hardware output. The buffer size
 *           is defined in MTK_IMG_ME_RMV_BUFFER_SIZE ()
 */
#define MTK_IMG_ME_L0RMV_BUFFER_SIZE (62208)
#define MTK_IMG_ME_L1RMV_BUFFER_SIZE (3888)

struct mtk_img_me_rmv_stats {
    struct mtk_img_me_mv_hw_buf me_rmv_buf;
};

/**
 * struct mtk_img_me_rmv_status -
 *
 * @me_fst_buf: The buffer for me frame status statistic hardware output. The buffer size
 *           is defined in MTK_IMG_ME_RMV_BUFFER_SIZE ()
 */
#define MTK_IMG_ME_L0WMV_BUFFER_SIZE (62208)
#define MTK_IMG_ME_L1WMV_BUFFER_SIZE (3888)

struct mtk_img_me_wmv_stats {
    struct mtk_img_me_mv_hw_buf me_wmv_buf;
};

/*
 **
 * struct mtk_img_me_mv_raw_stats_0 - me mv statistics buffer
 *
 * @me_rmv_available:  indicate that RMV buffer is ready or not in this buffer
 * @me_wmv_available: indicate that the WMV buffer is ready or not in this
 *      buffer
 *
 * @me_frame_status:  me fst statistics
 * @me_feature_match_blocks: me fmb statistics
 * @me_local_motion_info: me lmi statistics
 *
 * The statistic output in this structure may be pushed to the other
 * driver such as dip.
 */
struct mtk_img_me_mv_raw_stats_0 {
    __u8 me_l0_rmv0_available;
    __u8 me_l1_rmv0_available;
    __u8 me_l0_wmv0_available;
    __u8 me_l1_wmv0_available;


    struct mtk_img_me_rmv_stats  l0rmv0_stats;
    struct mtk_img_me_rmv_stats  l1rmv0_stats;
    struct mtk_img_me_wmv_stats  l0wmv0_stats;
    struct mtk_img_me_wmv_stats  l1wmv0_stats;
};

#endif  // HW_IMGSTREAM_SRC_DRV_COMMON_7_0_INCLUDE_CTRLMETA_ME_MV_STATS_H_

