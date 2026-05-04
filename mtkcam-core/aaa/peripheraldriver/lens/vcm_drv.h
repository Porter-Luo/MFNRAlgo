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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
/*
** $Log: lens_drv.h $
*
*/

#ifndef AAA_PERIPHERALDRIVER_LENS_VCM_DRV_H_
#define AAA_PERIPHERALDRIVER_LENS_VCM_DRV_H_

#include <semaphore.h>
#include <stdio.h>
#include <thread>

#define I2CCOMM_MAXSIZE 4

/* I2C format */
struct stVCM_I2CFormat {
    /* Register address */
    uint8_t Addr[I2CCOMM_MAXSIZE];
    uint8_t AddrNum;

    /* Register Data */
    uint8_t CtrlData[I2CCOMM_MAXSIZE];
    uint8_t BitR[I2CCOMM_MAXSIZE];
    uint8_t Mask1[I2CCOMM_MAXSIZE];
    uint8_t BitL[I2CCOMM_MAXSIZE];
    uint8_t Mask2[I2CCOMM_MAXSIZE];
    uint8_t DataNum;
};

#define I2CSEND_MAXSIZE 4

struct VcmDriverConfig {
    // Init param
    int32_t ctrl_delay_us;
    char wr_table[16][3];

    // Per-frame param
    int32_t slave_addr;
    uint8_t I2CSendNum;
    struct stVCM_I2CFormat I2Cfmt[I2CSEND_MAXSIZE];

    // Uninit param
    int32_t origin_focus_pos;
    int32_t move_steps;
    int32_t move_delay_us;
    char wr_rls_table[8][3];

    // Capacity
    int32_t vcm_bits;
    int32_t af_calib_bits;
};

struct VcmDriverCapability {
    uint32_t vcm_bit_depth;
    uint64_t vcm_settling_time;
    uint32_t af_calib_code_bits;
};

struct VcmFocusInformation {
  int32_t focus_position;
  int32_t previous_focus_position;
  int64_t moving_timestamp;  // Unit : us
  int64_t previous_moving_timestamp;
};

class VCMDrv {
 public:
  explicit VCMDrv(int32_t const sensor_index);
  virtual ~VCMDrv() {}

  static VCMDrv* GetInstance(int32_t const sensor_index);

  int32_t Init(int32_t sensor_id, int32_t module_id);
  int32_t Uninit();
  int32_t SetInitFocusPos(int32_t position);
  int32_t SetFocusPosition(int32_t position);
  int32_t GetFocusInformation(struct VcmFocusInformation* p_focus_info);
  int32_t GetDriverCapability(struct VcmDriverCapability* p_drv_cap);
  int32_t IsVcmSupported(int32_t sensor_id, int32_t module_id);
  int32_t NotifyStreamOn(void);
  int32_t NotifyStreamOff(void);

 private:
  int GetV4l2MediaDevice(char* media_name);
  int GetV4l2SubDevice(char* driver_name);
  int GetV4l2SubDevName(int major, int minor, char* subDevName);
  void* InitDrv(void);

 private:
  int32_t m_sensor_dev;
  int32_t m_sensor_index;

  int32_t m_user_count;
  int m_fd_driver;

  int32_t m_vcm_id;
  char m_vcm_drv_name[32];

  int32_t m_focus_position;
  int32_t m_previous_focus_position;
  int64_t m_moving_timestamp;           // Unit : us
  int64_t m_previous_moving_timestamp;  // Unit : us

  int64_t m_time1, m_time2;
  int32_t m_auto_test_enable;
  int32_t m_position_timestamp;

  int32_t m_last_end_position;
  int32_t m_init_pos;
  int32_t m_uninit_break;

  struct VcmDriverConfig m_vcmconfigs;

  std::thread m_thread;

  sem_t m_init_pos_sem;

  int32_t m_set_init_pos;
  int32_t m_init_done;
};

#endif  //  AAA_PERIPHERALDRIVER_LENS_VCM_DRV_H_
