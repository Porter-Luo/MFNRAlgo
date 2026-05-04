/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/*__FW_ME_TCY_FST_STRUCT_H__*/
#ifndef AAA_INCLUDE_FW_ME_FW_ME_TCY_FST_STRUCT_H_
#define AAA_INCLUDE_FW_ME_FW_ME_TCY_FST_STRUCT_H_

#include <MediaTypes.h>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// FW_ME_TCY_FST
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

typedef union {
    struct /* 0x1502B580 */ {
        FIELD TCY_TC_P1
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P2
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G1;

typedef union {
    struct /* 0x1502B584 */ {
        FIELD TCY_TC_P3
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P4
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G2;

typedef union {
    struct /* 0x1502B588 */ {
        FIELD TCY_TC_P5
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P6
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G3;

typedef union {
    struct /* 0x1502B58C */ {
        FIELD TCY_TC_P7
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P8
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G4;

typedef union {
    struct /* 0x1502B590 */ {
        FIELD TCY_TC_P9
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P10
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G5;

typedef union {
    struct /* 0x1502B594 */ {
        FIELD TCY_TC_P11
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P12
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G6;

typedef union {
    struct /* 0x1502B598 */ {
        FIELD TCY_TC_P13
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P14
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G7;

typedef union {
    struct /* 0x1502B59C */ {
        FIELD TCY_TC_P15
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P16
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G8;

typedef union {
    struct /* 0x1502B5A0 */ {
        FIELD TCY_TC_P17
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P18
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G9;

typedef union {
    struct /* 0x1502B5A4 */ {
        FIELD TCY_TC_P19
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P20
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G10;

typedef union {
    struct /* 0x1502B5A8 */ {
        FIELD TCY_TC_P21
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P22
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G11;

typedef union {
    struct /* 0x1502B5AC */ {
        FIELD TCY_TC_P23
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P24
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G12;

typedef union {
    struct /* 0x1502B5B0 */ {
        FIELD TCY_TC_P25
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P26
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G13;

typedef union {
    struct /* 0x1502B5B4 */ {
        FIELD TCY_TC_P27
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P28
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G14;

typedef union {
    struct /* 0x1502B5B8 */ {
        FIELD TCY_TC_P29
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P30
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G15;

typedef union {
    struct /* 0x1502B5BC */ {
        FIELD TCY_TC_P31
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P32
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G16;

typedef union {
    struct /* 0x1502B5C0 */ {
        FIELD TCY_TC_P33
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P34
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G17;

typedef union {
    struct /* 0x1502B5C4 */ {
        FIELD TCY_TC_P35
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P36
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G18;

typedef union {
    struct /* 0x1502B5C8 */ {
        FIELD TCY_TC_P37
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P38
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G19;

typedef union {
    struct /* 0x1502B5CC */ {
        FIELD TCY_TC_P39
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P40
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G20;

typedef union {
    struct /* 0x1502B5D0 */ {
        FIELD TCY_TC_P41
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P42
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G21;

typedef union {
    struct /* 0x1502B5D4 */ {
        FIELD TCY_TC_P43
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P44
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G22;

typedef union {
    struct /* 0x1502B5D8 */ {
        FIELD TCY_TC_P45
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P46
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G23;

typedef union {
    struct /* 0x1502B5DC */ {
        FIELD TCY_TC_P47
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P48
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G24;

typedef union {
    struct /* 0x1502B5E0 */ {
        FIELD TCY_TC_P49
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P50
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G25;

typedef union {
    struct /* 0x1502B5E4 */ {
        FIELD TCY_TC_P51
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P52
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G26;

typedef union {
    struct /* 0x1502B5E8 */ {
        FIELD TCY_TC_P53
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P54
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G27;

typedef union {
    struct /* 0x1502B5EC */ {
        FIELD TCY_TC_P55
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P56
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G28;

typedef union {
    struct /* 0x1502B5F0 */ {
        FIELD TCY_TC_P57
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P58
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G29;

typedef union {
    struct /* 0x1502B5F4 */ {
        FIELD TCY_TC_P59
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P60
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G30;

typedef union {
    struct /* 0x1502B5F8 */ {
        FIELD TCY_TC_P61
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P62
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G31;

typedef union {
    struct /* 0x1502B5FC */ {
        FIELD TCY_TC_P63
            : 11;    /*  0..10, 0x000007ff */
        FIELD rsv_11
            : 5;    /* 11..15, 0x0000f800 */
        FIELD TCY_TC_P64
            : 11;    /* 16..26, 0x07ff0000 */
        FIELD rsv_27
            : 5;    /* 27..31, 0xf8000000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_TC_G32;

typedef union {
    struct /* 0x1502B600 */ {
        FIELD TCY_U_GAIN
            : 6;    /*  0.. 5, 0x0000003f */
        FIELD rsv_6
            : 2;    /*  6.. 7, 0x000000c0 */
        FIELD TCY_V_GAIN
            : 6;    /*  8..13, 0x00003f00 */
        FIELD rsv_14
            : 18;    /* 14..31, 0xffffc000 */
    } bits;
    MUINT32 val;
} REG_FWME_TCY_GAIN;

typedef struct {
    REG_FWME_TCY_TC_G1
        TCY_TC_G1;                                        /* B580, 0x1502B580 */
    REG_FWME_TCY_TC_G2
        TCY_TC_G2;                                        /* B584, 0x1502B584 */
    REG_FWME_TCY_TC_G3
        TCY_TC_G3;                                        /* B588, 0x1502B588 */
    REG_FWME_TCY_TC_G4
        TCY_TC_G4;                                        /* B58C, 0x1502B58C */
    REG_FWME_TCY_TC_G5
        TCY_TC_G5;                                        /* B590, 0x1502B590 */
    REG_FWME_TCY_TC_G6
        TCY_TC_G6;                                        /* B594, 0x1502B594 */
    REG_FWME_TCY_TC_G7
        TCY_TC_G7;                                        /* B598, 0x1502B598 */
    REG_FWME_TCY_TC_G8
        TCY_TC_G8;                                        /* B59C, 0x1502B59C */
    REG_FWME_TCY_TC_G9
        TCY_TC_G9;                                        /* B5A0, 0x1502B5A0 */
    REG_FWME_TCY_TC_G10
        TCY_TC_G10;                                       /* B5A4, 0x1502B5A4 */
    REG_FWME_TCY_TC_G11
        TCY_TC_G11;                                       /* B5A8, 0x1502B5A8 */
    REG_FWME_TCY_TC_G12
        TCY_TC_G12;                                       /* B5AC, 0x1502B5AC */
    REG_FWME_TCY_TC_G13
        TCY_TC_G13;                                       /* B5B0, 0x1502B5B0 */
    REG_FWME_TCY_TC_G14
        TCY_TC_G14;                                       /* B5B4, 0x1502B5B4 */
    REG_FWME_TCY_TC_G15
        TCY_TC_G15;                                       /* B5B8, 0x1502B5B8 */
    REG_FWME_TCY_TC_G16
        TCY_TC_G16;                                       /* B5BC, 0x1502B5BC */
    REG_FWME_TCY_TC_G17
        TCY_TC_G17;                                       /* B5C0, 0x1502B5C0 */
    REG_FWME_TCY_TC_G18
        TCY_TC_G18;                                       /* B5C4, 0x1502B5C4 */
    REG_FWME_TCY_TC_G19
        TCY_TC_G19;                                       /* B5C8, 0x1502B5C8 */
    REG_FWME_TCY_TC_G20
        TCY_TC_G20;                                       /* B5CC, 0x1502B5CC */
    REG_FWME_TCY_TC_G21
        TCY_TC_G21;                                       /* B5D0, 0x1502B5D0 */
    REG_FWME_TCY_TC_G22
        TCY_TC_G22;                                       /* B5D4, 0x1502B5D4 */
    REG_FWME_TCY_TC_G23
        TCY_TC_G23;                                       /* B5D8, 0x1502B5D8 */
    REG_FWME_TCY_TC_G24
        TCY_TC_G24;                                       /* B5DC, 0x1502B5DC */
    REG_FWME_TCY_TC_G25
        TCY_TC_G25;                                       /* B5E0, 0x1502B5E0 */
    REG_FWME_TCY_TC_G26
        TCY_TC_G26;                                       /* B5E4, 0x1502B5E4 */
    REG_FWME_TCY_TC_G27
        TCY_TC_G27;                                       /* B5E8, 0x1502B5E8 */
    REG_FWME_TCY_TC_G28
        TCY_TC_G28;                                       /* B5EC, 0x1502B5EC */
    REG_FWME_TCY_TC_G29
        TCY_TC_G29;                                       /* B5F0, 0x1502B5F0 */
    REG_FWME_TCY_TC_G30
        TCY_TC_G30;                                       /* B5F4, 0x1502B5F4 */
    REG_FWME_TCY_TC_G31
        TCY_TC_G31;                                       /* B5F8, 0x1502B5F8 */
    REG_FWME_TCY_TC_G32
        TCY_TC_G32;                                       /* B5FC, 0x1502B5FC */
    REG_FWME_TCY_GAIN
        TCY_GAIN;                                         /* B600, 0x1502B600 */
} TCY_CURVE_T;

typedef union {
  typedef TCY_CURVE_T reg_set;
  reg_set curve;
  MUINT32 val[33];
} TO_ME_TCY_TCY_CURVE_CP_T;

typedef struct {
    FIELD SLOPE_0 : 8;
    FIELD SLOPE_1 : 8;
    FIELD SLOPE_2 : 8;
    FIELD SLOPE_3 : 8;
} TCY_SLOPE_T1;

typedef struct {
    FIELD SLOPE_4 : 8;
    FIELD SLOPE_5 : 8;
    FIELD SLOPE_6 : 8;
    FIELD SLOPE_7 : 8;
} TCY_SLOPE_T2;

typedef struct {
    FIELD SLOPE_8 : 8;
    FIELD SLOPE_9 : 8;
    FIELD SLOPE_A : 8;
    FIELD SLOPE_B : 8;
} TCY_SLOPE_T3;

typedef struct {
    FIELD SLOPE_C : 8;
    FIELD SLOPE_D : 8;
    FIELD SLOPE_E : 8;
    FIELD SLOPE_F : 8;
} TCY_SLOPE_T4;

typedef struct {
    TCY_SLOPE_T1 TCY_SLOPE_0;
    TCY_SLOPE_T2 TCY_SLOPE_4;
    TCY_SLOPE_T3 TCY_SLOPE_8;
    TCY_SLOPE_T4 TCY_SLOPE_C;
} TCY_CRUVE_SLOPE_T;

typedef union {
  typedef TCY_CRUVE_SLOPE_T reg_set;
  reg_set slope;
  MUINT32 val[4];
} TO_FW_ME_TCY_CRUVE_SLOPE_T;

typedef struct {
  FIELD TCY_STR_LV_0 : 8;
  FIELD TCY_STR_LV_1 : 8;
  FIELD rsv_16 : 16;
} TCY_STRENGTH_T;

typedef union {
  typedef TCY_STRENGTH_T reg_set;
  reg_set strength;
  MUINT32 val;
} TO_FW_ME_TCY_STRENGTH_T;

typedef union {
  struct {
    TO_ME_TCY_TCY_CURVE_CP_T output_tcy_curve;
    TO_FW_ME_TCY_CRUVE_SLOPE_T output_tcy_slope;
    TO_FW_ME_TCY_STRENGTH_T output_tcy_str;
  };
  enum { COUNT = 82 };
  MUINT32 set[COUNT];
} FW_ME_TCY_FST_T;

#endif  // AAA_INCLUDE_FW_ME_FW_ME_TCY_FST_STRUCT_H_
