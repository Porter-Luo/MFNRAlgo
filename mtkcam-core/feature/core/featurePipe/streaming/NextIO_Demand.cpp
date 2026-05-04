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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include <list>
#include <memory>

#include "featurePipe/streaming/NextIO_Demand.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

NextIO_DemandHint::NextIO_DemandHint() {
}

NextIO_DemandHint::NextIO_DemandHint(const StreamSet_T& pathSet,
                                     const StreamSet_T& outSet)
  : mPathSet(pathSet)
  , mOutSet(outSet) {
}

bool NextIO_DemandHint::onPath() const {
  return mPathSet.has(mOutSet);
}

NextIO_Demand::Entry::Entry() {
}

NextIO_Demand::Entry::Entry(const NextIO& nextIO,
                            const std::shared_ptr<IBufferPool>& pool)
  : mStream(nextIO.mStream)
  , mNextIO(nextIO)
  , mPool(pool) {
  mNextIO.mIsValid = true;
  mNextIO.mIsAppOut = false;
}

NextIO_Demand::NextIO_Demand() {
}

NextIO_Demand::NextIO_Demand(bool run)
  : mRun(run) {
}

void NextIO_Demand::setRun(bool run) {
  mRun = run;
}

void NextIO_Demand::add(const NextIO& nextIO,
                        const std::shared_ptr<IBufferPool>& pool) {
  mList.emplace_back(nextIO, pool);
}

bool NextIO_Demand::queryRun() const {
  return mRun;
}

std::list<NextIO_Demand::Entry> NextIO_Demand::queryIO() const {
  return mList;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
