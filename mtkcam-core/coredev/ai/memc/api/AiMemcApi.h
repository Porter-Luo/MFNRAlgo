/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * Copyright  (C) 2023  MediaTek Inc. All rights reserved.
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

#ifndef COREDEV_AI_MEMC_API_AIMEMCAPI_H_
#define COREDEV_AI_MEMC_API_AIMEMCAPI_H_

#include <stdint.h>

__BEGIN_DECLS

typedef struct {
  uint32_t bufferId;
  int32_t fd;
  size_t bufSizeByte;
  size_t bufOffsetByte;
  void* bufHandle;
  uint32_t width;
  uint32_t height;
  uint32_t format;
} MemcBufParams;

typedef struct {
  uint32_t aiMemcReqId;
  bool success;
  uint64_t outputTimeStamps;
} MemcOutputParams;

typedef enum {
  Normal = 0,    /// < Normal Mode.
  Bypass = 1,    /// < Do nothing.
  Fallback = 2,  ///< No AI, force GPU fallback.
} MemcExeMode;

/// An Ai Memc API returns an error code to show the status of execution.
typedef enum {
  AIMEMC_NO_ERROR = 0,         ///< 0: The API is complete successfully.
  AIMEMC_OUT_OF_MEMORY = 1,    ///< 1: Memory is not enough for the API.
  AIMEMC_INCOMPLETE = 2,       ///< 2: Not in use.
  AIMEMC_UNEXPECTED_NULL = 3,  ///< 3: A required pointer is null.
  AIMEMC_BAD_DATA = 4,         ///< 4: Failed to load data or set input/output.
  AIMEMC_BAD_STATE = 5,        ///< 5: Not in use.
  AIMEMC_RUNTIME_ERROR = 6,    ///< 6: Hardware  return unexpectedly.
} MemcAPIErrorCode;

int32_t AiMemcApi_create(void** handler,
                         uint32_t width,
                         uint32_t height,
                         uint32_t format);
typedef int (*FnAiMemcApi_create)(void** handler,
                                  uint32_t width,
                                  uint32_t height,
                                  uint32_t format);

int32_t AiMemcApi_applyApu(void* handler,
                           MemcExeMode mode,
                           const MemcBufParams* inT0,
                           const MemcBufParams* inT1,
                           const MemcBufParams* out,
                           uint32_t* aiMemcReqId);
typedef int (*FnAiMemcApi_applyApu)(void* handler,
                                    MemcExeMode mode,
                                    const MemcBufParams* inT0,
                                    const MemcBufParams* inT1,
                                    const MemcBufParams* out,
                                    uint32_t* aiMemcReqId);

int32_t AiMemcApi_getResult(void* handler, MemcOutputParams* params);
typedef int (*FnAiMemcApi_getResult)(void* handler, MemcOutputParams* params);

void AiMemcApi_release(void* handler);
typedef void (*FnAiMemcApi_release)(void* handler);

__END_DECLS

#endif  // COREDEV_AI_MEMC_API_AIMEMCAPI_H_
