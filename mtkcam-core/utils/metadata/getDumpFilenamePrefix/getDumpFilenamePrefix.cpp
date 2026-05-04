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

#include "mtkcam-interfaces/utils/metadata/getDumpFilenamePrefix.h"

#include <stdio.h>
#include <string.h>

#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

namespace NSCam {

template <typename T>
inline MBOOL QUERY_ENTRY_SINGLE(const IMetadata& metadata,
                                MINT32 entry_tag,
                                T& value) {
  IMetadata::IEntry entry = metadata.entryFor(entry_tag);
  if (entry.tag() != IMetadata::IEntry::BAD_TAG) {
    value = entry.itemAt(0, Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

const char* getDumpFilenamePrefix(char* pPrefix,
                                  int nPrefix,
                                  const IMetadata* /*appMeta*/,
                                  const IMetadata* halMeta) {
  MINT32 t32;
  MUINT32 UniqueKey = 0, FrameNo = 0, RequestNo = 0;
  char* ptr = pPrefix;
  int n;

  if (halMeta == NULL) {
    return "";
  }
  if (pPrefix == NULL) {
    return "";
  }

  n = snprintf(ptr, nPrefix, "/sdcard/camera_dump/");
  n = (n >= 0) ? n : 0;
  ptr += n;
  nPrefix -= n;

  if (QUERY_ENTRY_SINGLE(*halMeta, MTK_PIPELINE_UNIQUE_KEY, t32)) {
    UniqueKey = (MUINT32)t32;
    if (UniqueKey > 999999999)
      UniqueKey = 999999999;
    n = snprintf(ptr, nPrefix, "%09d", UniqueKey);
  } else {
    n = snprintf(ptr, nPrefix, "uniquekey");
  }
  n = (n >= 0) ? n : 0;
  ptr += n;
  nPrefix -= n;

  if (QUERY_ENTRY_SINGLE(*halMeta, MTK_PIPELINE_FRAME_NUMBER, t32)) {
    FrameNo = (MUINT32)t32;
    if (FrameNo > 99999999)
      FrameNo = 99999999;
    n = snprintf(ptr, nPrefix, "-%04d", FrameNo);
  } else {
    n = snprintf(ptr, nPrefix, "-frme");
  }
  n = (n >= 0) ? n : 0;
  ptr += n;
  nPrefix -= n;

  if (QUERY_ENTRY_SINGLE(*halMeta, MTK_PIPELINE_REQUEST_NUMBER, t32)) {
    RequestNo = (MUINT32)t32;
    if (RequestNo > 9999)
      RequestNo = 9999;
    n = snprintf(ptr, nPrefix, "-%04d", RequestNo);
  } else {
    n = snprintf(ptr, nPrefix, "-rqst");
  }
  n = (n >= 0) ? n : 0;
  ptr += n;
  nPrefix -= n;

  return pPrefix;
}

};  // namespace NSCam
