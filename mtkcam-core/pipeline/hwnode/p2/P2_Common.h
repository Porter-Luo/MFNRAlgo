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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef PIPELINE_HWNODE_P2_P2_COMMON_H_
#define PIPELINE_HWNODE_P2_P2_COMMON_H_

#include <set>
#include <vector>

#include "P2_Header.h"
#include "P2_Logger.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2_Common
#define P2_TRACE TRACE_P2_COMMON
#include "P2_LogHeader.h"

namespace P2 {

#define INVALID_P1_ISO_VAL (-99999)

template <typename T>
MBOOL tryGet(const IMetadata& meta, MUINT32 tag, T& val) {
  MBOOL ret = MFALSE;
  IMetadata::IEntry entry = meta.entryFor(tag);
  if (!entry.isEmpty()) {
    val = entry.itemAt(0, Type2Type<T>());
    ret = MTRUE;
  }
  return ret;
}

template <typename T>
MBOOL tryGet(const IMetadata* meta, MUINT32 tag, T& val) {
  return (meta != NULL) ? tryGet<T>(*meta, tag, val) : MFALSE;
}

template <typename T>
MBOOL tryGetFloat(const IMetadata& meta, MUINT32 tag, MRectF& val) {
  MBOOL ret = MFALSE;
  IMetadata::IEntry entry = meta.entryFor(tag);
  if (entry.count() >= 4) {
    val.p.x = entry.itemAt(0, Type2Type<T>());
    val.p.y = entry.itemAt(1, Type2Type<T>());
    val.s.w = entry.itemAt(2, Type2Type<T>());
    val.s.h = entry.itemAt(3, Type2Type<T>());
    ret = MTRUE;
  }
  if (entry.count() > 4) {
    CAM_ULOGW(NSCam::Utils::ULog::MOD_P2_PROC_COMMON,
      "Get meta(%p)(%d) fail: has %d entries.", &meta, tag, entry.count());
  }
  return ret;
}

template <typename T>
MBOOL tryGetFloat(const IMetadata* meta, MUINT32 tag, MRectF& val) {
  return (meta != NULL) ? tryGetFloat<T>(*meta, tag, val) : MFALSE;
}

template <typename T>
MBOOL trySet(IMetadata& meta, MUINT32 tag, const T& val) {
  MBOOL ret = MFALSE;
  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  ret = (meta.update(tag, entry) == 0);
  return ret;
}

template <typename T>
MBOOL trySet(IMetadata* meta, MUINT32 tag, const T& val) {
  return (meta != NULL) ? trySet<T>(*meta, tag, val) : MFALSE;
}

template <typename T>
MVOID getVector(const IMetadata& meta, MUINT32 tag, std::vector<T>& vector) {
  IMetadata::IEntry entry = meta.entryFor(tag);
  MUINT32 count = entry.count();
  vector.resize(count);
  for (MUINT32 i = 0; i < count; ++i) {
    vector[i] = entry.itemAt(i, Type2Type<T>());
  }
}

template <typename T>
MVOID getVector(const IMetadata* meta, MUINT32 tag, std::vector<T>& vector) {
  if (meta != NULL) {
    getVector<T>(*meta, tag, vector);
  }
}

template <typename T>
MVOID getSet(const IMetadata& meta, MUINT32 tag, std::set<T>& outSet) {
  IMetadata::IEntry entry = meta.entryFor(tag);
  MUINT32 count = entry.count();
  for (MUINT32 i = 0; i < count; ++i) {
    outSet.insert(entry.itemAt(i, Type2Type<T>()));
  }
}

template <typename T>
MVOID getSet(const IMetadata* meta, MUINT32 tag, std::set<T>& outSet) {
  if (meta != NULL) {
    getSet<T>(*meta, tag, outSet);
  }
}

template <typename T>
MVOID setVector(IMetadata& meta, MUINT32 tag, std::vector<T>& vector) {
  if (vector.size() > 0) {
    IMetadata::IEntry entry(tag);
    for (auto& item : vector) {
      entry.push_back(item, Type2Type<T>());
    }
    meta.update(tag, entry);
  }
}

template <typename T>
MVOID setVector(IMetadata* meta, MUINT32 tag, std::vector<T>& vector) {
  if (meta != NULL) {
    setVector<T>(*meta, tag, vector);
  }
}

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_COMMON_H_
