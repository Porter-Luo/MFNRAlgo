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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#include <p2g/pathEngine/PathEngine_type.h>

#include <list>
#include <memory>
#include <vector>

#ifdef _LOCAL_HOST_UT_
// #include "test/UT_LogUtil.h"
#else  // _LOCAL_HOST_UT_
#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2G_PathEngine"
#define PIPE_TRACE TRACE_P2G_PATH_ENGINE
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);
#endif  // _LOCAL_HOST_UT_

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

void PEU_AttrSet::add(Attr attr) {
  mAttr |= (1 << static_cast<ATTR_INT_T>(attr));
}

bool PEU_AttrSet::has(Attr attr) const {
  return (mAttr & (1 << static_cast<ATTR_INT_T>(attr)));
}

PEU_AttrSet::operator bool() const {
  return !!mAttr;
}

PEU::PEU(int32_t batchIdx)
  : mBatchIdx(batchIdx) {
}

PEU::PEU(Stage stage, int32_t batchIdx)
  : mStage(stage),
    mType(toType(stage)),
    mBatchIdx(batchIdx) {
}

void PEU::addAttr(const Attr& attr) {
  mAttrSet.add(attr);
}

bool PEU::hasAttr(const Attr& attr) const {
  return mAttrSet.has(attr);
}

bool PEU::isSW() const {
  return (mType == Type::SW_DS) ||
         (mType == Type::SW_DIP) ||
         (mType == Type::SW_PQDIP) ||
         (mType == Type::SW_WPE) ||
         (mType == Type::SW_ME) ||
         (mType == Type::SW_WMR);
}

bool PEU::isHW() const {
  return (mType == Type::HW_DS) ||
         (mType == Type::HW_DIP) ||
         (mType == Type::HW_PQDIP) ||
         (mType == Type::HW_WPE) ||
         (mType == Type::HW_ME) ||
         (mType == Type::HW_MM);
}

bool PEU::isWMP() const {
  return (mType == Type::SW_ME_FWMVP);
}

bool PEU::isSYS() const {
  return (mType == Type::SW_ME_GYRO);
}

void PEU::applyLink(std::vector<LazyImg*>& bufRelavence) {
  mHWIn.applyLink(bufRelavence);
  mHWOut.applyLink(bufRelavence);
  mSWIn.applyLink(bufRelavence);
  mSWOut.applyLink(bufRelavence);
  mWMPIn.applyLink(bufRelavence);
  mWMPOut.applyLink(bufRelavence);
  mSYSOut.applyLink(bufRelavence);
  mFrameDone.applyLink();
  mNotifyFences.applyLink();
  mWaitFences.applyLink();
}

RefPath::RefPath() : mpPath(std::make_shared<Path>()) {
}

RefPath::RefPath(const FrameSetting& frameSetting, std::list<PEU>&& tmpPEUs)
  : RefPath() {
  mpPath->mFrameSetting = frameSetting;
  mpPath->mPEUs.splice(mpPath->mPEUs.end(), tmpPEUs);
}

RefPath::RefPath(const FrameSetting& frameSetting, std::list<PEU*>& tmpPEUPtrs)
  : RefPath() {
  mpPath->mFrameSetting = frameSetting;
  for (auto &peuPtr : tmpPEUPtrs) {
    mpPath->mPEUs.push_back(*peuPtr);
  }
}

size_t RefPath::size() const {
  return mpPath->mPEUs.size();
}

bool RefPath::empty() const {
  return mpPath->empty();
}

RefPath::T_PeuIt RefPath::begin() {
  return mpPath->mPEUs.begin();
}

RefPath::T_PeuIt RefPath::end() {
  return mpPath->mPEUs.end();
}

RefPath::T_PeuConstIt RefPath::begin() const {
  return mpPath->mPEUs.begin();
}

RefPath::T_PeuConstIt RefPath::end() const {
  return mpPath->mPEUs.end();
}

FrameSetting RefPath::getFrameSetting() const {
  return mpPath->mFrameSetting;
}

PassData RefPath::getPassData() const {
  return mpPath->mFrameSetting.mPassData;
}

PPUtil::SENSOR_ID RefPath::getSensorID() const {
  return mpPath->mFrameSetting.mSensorID;
}

unsigned RefPath::getReqNo() const {
  return mpPath->mFrameSetting.mReqNo;
}

PathTable::PathTable() {
}

bool isBreak(PEU::Stage stage) {
  return stage == CTRL_BREAK;
}

bool isBreak(const PEU& peu) {
  return isBreak(peu.mStage);
}

bool isCtrl(PEU::Type type) {
  return type == PEU::Type::CTRL_TYPE;
}

bool isCtrl(const PEU& peu) {
  return isCtrl(peu.mType);
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
