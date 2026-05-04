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

#include <flash_duty.h>
#include <camera_custom_flash_nvram.h>

int FlashDuty::ind2duty(int dutyIndex,
                        int* duty,
                        int* dutyLt,
                        int dutyNum,
                        int dutyNumLt,
                        int isDual) {
  /* verify index */
  if (dutyIndex < 0 || dutyIndex >= FLASH_CUSTOM_MAX_DUTY_NUM)
    goto err_exit;

  /* convert index to duty */
  if (isDual) {
    if (dutyIndex >= (dutyNum + 1) * (dutyNumLt + 1))
      goto err_exit;
    *duty = dutyIndex % (dutyNum + 1) - 1;
    *dutyLt = dutyIndex / (dutyNum + 1) - 1;
  } else {
    if (dutyIndex >= dutyNum)
      goto err_exit;
    *duty = dutyIndex;
    *dutyLt = -1;
  }

  return 0;
err_exit:
  return -1;
}

int FlashDuty::duty2ind(int* dutyIndex,
                        int duty,
                        int dutyLt,
                        int dutyNum,
                        int dutyNumLt,
                        int isDual) {
  /* convert duty to index */
  if (isDual) {
    if (duty < -1 || duty > dutyNum || dutyLt < -1 || dutyLt >= dutyNumLt)
      goto err_exit;
    *dutyIndex = (dutyLt + 1) * (dutyNum + 1) + (duty + 1);
  } else {
    if (duty < 0 || duty > dutyNum)
      goto err_exit;
    *dutyIndex = duty;
  }

  /* check index */
  if (*dutyIndex >= FLASH_CUSTOM_MAX_DUTY_NUM || *dutyIndex < 0)
    goto err_exit;

  return 0;
err_exit:
  return -1;
}
