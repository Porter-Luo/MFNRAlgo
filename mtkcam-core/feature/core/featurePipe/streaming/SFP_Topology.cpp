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
#include <set>

#include "featurePipe/streaming/SFP_Topology.h"

#include "DebugControl.h"
#define PIPE_CLASS_TAG "SFP_Topology"
#define PIPE_TRACE TRACE_SFP_TOPOLOGY
#include "featurePipe/core/include/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {


namespace NSTopology {

template <typename T> using LIST = std::list<T>;
template <typename T> using AGG = std::initializer_list<T>;
template <typename T> using REF = std::reference_wrapper<T>;
template <typename T> using LIST_REF_AGG = AGG<REF<LIST<T>>>;

template <typename T>
void xadd(AGG<REF<LIST<T>>> lists, AGG<T> items) {
  LIST<T> valid;
  for (const T& item : items) {
    if (item) {
      valid.push_back(item);
    }
  }
  for (LIST<T>& list : lists) {
    list.insert(list.end(), valid.begin(), valid.end());
  }
}

SFPNode* in(const Group& group) {
  return group.mIn;
}

SFPNode* out(const Group& group) {
  return group.mOut;
}

ConnTool::ConnTool(const FUNC_CONN_NODE& func)
  : mConn(func) {
}

void ConnTool::operator()(SFPNode* src, SFPNode* dst,
                          DataID srcID, DataID dstID,
                          ConnectionType conn) const {
  if (src && dst && mConn) {
    mConn(*src, *dst, srcID, dstID, conn);
  }
}

void ConnTool::operator()(SFPNode* src, SFPNode* dst,
                          DataID id,
                          ConnectionType conn) const {
  operator()(src, dst, id, id, conn);
}

Group::Group() {
}

Group::Group(SFPNode* in, SFPNode* out)
  : mIn(in)
  , mOut(out) {
}

Group::operator bool() const {
  return mIn && mOut;
}

bool Group::isValid() const {
  return mIn && mOut;
}

bool Group::isOneNode() const {
  return (mIn == mOut);
}

FuncNode::FuncNode() {
}

FuncNode::FuncNode(SFPNode* node, bool use)
  : mNode(use ? node : NULL)
  , mUse(use && node) {
}

void FuncNode::clear() {
  mUse = false;
  mNode = NULL;
}

FuncNode::operator bool() const {
  return mUse;
}

SFPNode* FuncNode::get() const {
  return mNode;
}

Group FuncNode::toGroup() const {
  return Group(mNode, mNode);
}

TwinNode::TwinNode() {
}

TwinNode::TwinNode(SFPNode* node, TwinUsage usage)
  : mCfgUsage(usage)
  , mCfgA(node, node) {
  if (isOneNode(usage)) {
    config(mCfgA, mCfgA, usage);
  }
}

TwinNode::TwinNode(SFPNode* nodeA, SFPNode* nodeB, TwinUsage usage)
  : mCfgUsage(usage)
  , mCfgA(nodeA, nodeA)
  , mCfgB(nodeB, nodeB) {
  config(mCfgA, mCfgB, usage);
}

TwinNode::TwinNode(const Group& group, TwinUsage usage)
  : mCfgUsage(usage)
  , mCfgA(group) {
  if (isOneNode(usage)) {
    config(mCfgA, mCfgA, usage);
  }
}

TwinNode::TwinNode(const Group& groupA, const Group& groupB, TwinUsage usage)
  : mCfgUsage(usage)
  , mCfgA(groupA)
  , mCfgB(groupB) {
  config(groupA, groupB, usage);
}

TwinNode::operator bool() const {
  return isValid();
}

bool TwinNode::isValid() const {
  return (mUsage != TwinUsage::NOT_USE);
}

bool TwinNode::isOneNode() const {
  return isOneNode(mUsage);
}

bool TwinNode::isOneNode_PR() const {
  return isOneNode_PR(mUsage);
}

bool TwinNode::isTwoNode() const {
  return isTwoNode(mUsage);
}

bool TwinNode::isTwoNode_MS() const {
  return isTwoNode_MS(mUsage);
}

bool TwinNode::isTwoNode_PR() const {
  return isTwoNode_PR(mUsage);
}

bool TwinNode::isUseA() const {
  return isUseA(mUsage);
}

bool TwinNode::isUseB() const {
  return isUseB(mUsage);
}

SFPNode* TwinNode::getInA() const {
  return mGroupA.mIn;
}

SFPNode* TwinNode::getInB() const {
  return mGroupB.mIn;
}

SFPNode* TwinNode::getOutA() const {
  return mGroupA.mOut;
}

SFPNode* TwinNode::getOutB() const {
  return mGroupB.mOut;
}

Group TwinNode::P() const {
  return mGroupA;
}

Group TwinNode::R() const {
  return mGroupB;
}

Group TwinNode::M() const {
  return mGroupA;
}

Group TwinNode::S() const {
  return mGroupB;
}

void TwinNode::config(const Group& groupA, const Group& groupB,
                      TwinUsage usage) {
  bool shareA = (usage == TwinUsage::ONE_NODE_P_R);
  bool twoNode = isTwoNode(usage);
  bool needA = (shareA || twoNode ||
                usage == TwinUsage::ONE_NODE_P_ONLY);
  bool needB = (twoNode ||
                usage == TwinUsage::ONE_NODE_R_ONLY);
  bool okA = !needA || groupA.isValid();
  bool okB = !needB || groupB.isValid();
  if (okA && okB) {
    mUsage = usage;
    mGroupA = needA ? groupA : Group();
    mGroupB = shareA ? groupA : needB ? groupB : Group();
  }
}

bool TwinNode::isOneNode(TwinUsage usage) {
  return (usage == TwinUsage::ONE_NODE_P_R ||
          usage == TwinUsage::ONE_NODE_P_ONLY ||
          usage == TwinUsage::ONE_NODE_R_ONLY);
}

bool TwinNode::isOneNode_PR(TwinUsage usage) {
  return (usage == TwinUsage::ONE_NODE_P_R);
}

bool TwinNode::isTwoNode(TwinUsage usage) {
  return (usage == TwinUsage::TWO_NODE_P_R ||
          usage == TwinUsage::TWO_NODE_M_S);
}

bool TwinNode::isTwoNode_MS(TwinUsage usage) {
  return (usage == TwinUsage::TWO_NODE_M_S);
}

bool TwinNode::isTwoNode_PR(TwinUsage usage) {
  return (usage == TwinUsage::TWO_NODE_P_R);
}

bool TwinNode::isUseA(TwinUsage usage) {
  return (isTwoNode(usage) ||
          usage == TwinUsage::ONE_NODE_P_R ||
          usage == TwinUsage::ONE_NODE_P_ONLY);
}

bool TwinNode::isUseB(TwinUsage usage) {
  return (isTwoNode(usage) ||
          usage == TwinUsage::ONE_NODE_R_ONLY);
}

TwinNode_P2A::TwinNode_P2A() {
}

TwinNode_P2A::TwinNode_P2A(const SubNodes& sub, TwinUsage usage)
  : TwinNode(toGroup(sub), usage) {
  if (isUseA()) mSubA = sub;
  if (isUseB()) mSubB = sub;
}

TwinNode_P2A::TwinNode_P2A(const SubNodes& subA, const SubNodes& subB,
                           TwinUsage usage)
  : TwinNode(toGroup(subA), toGroup(subB), usage) {
  if (isUseA()) mSubA = subA;
  if (isUseB()) mSubB = subB;
}

void TwinNode_P2A::applyConn(const ConnTool& conn) const {
  for (const auto& sub : { mSubA, mSubB }) {
    conn(sub.mP2A,  sub.mME,    ID_P2G_TO_ME,    ConnTool::DIRECT);
    conn(sub.mP2A,  sub.mDS,    ID_P2G_TO_DS,    ConnTool::DIRECT);
    conn(sub.mP2A,  sub.mDIP,   ID_P2G_TO_DIP,   ConnTool::DIRECT);
    conn(sub.mME,   sub.mDS,    ID_ME_TO_DS,     ConnTool::DIRECT);
    conn(sub.mDS,   sub.mDIP,   ID_DS_TO_DIP,    ConnTool::DIRECT);
  }
}

Group TwinNode_P2A::toGroup(const SubNodes& sub) {
  return Group(sub.mP2A, sub.mDIP);
}

TwinNode_TPI::TwinNode_TPI() {
}

TwinNode_TPI::TwinNode_TPI(const SubNodes& sub, TwinUsage usage)
  : TwinNode(toGroup(sub), usage) {
  if (isUseA()) mSubA = sub;
  if (isUseB()) mSubB = sub;
}

TwinNode_TPI::TwinNode_TPI(const SubNodes& subA, const SubNodes& subB,
                           TwinUsage usage)
  : TwinNode(toGroup(subA), toGroup(subB), usage) {
  if (isUseA()) mSubA = subA;
  if (isUseB()) mSubB = subB;
}

void TwinNode_TPI::applyConn(const ConnTool& conn) const {
  for (const auto& sub : { mSubA, mSubB }) {
    SFPNode* prev = NULL;
    for (SFPNode* curr : sub.mNodes) {
      if (curr) {
        conn(prev, curr, ID_TPI_TO_NEXT);
        prev = curr;
      }
    }
  }
}

Group TwinNode_TPI::toGroup(const SubNodes& sub) {
  SFPNode* in = NULL;
  SFPNode* out = NULL;
  for (SFPNode* node : sub.mNodes) {
    if (!in && node) {
      in = node;
    }
    if (node) {
      out = node;
    }
  }
  return Group(in, out);
}

void MainConnMap::add(Type type, const GROUP_LIST& list) {
  SFPNode* prev = NULL;
  for (const auto& curr : list) {
    if (curr) {
      add(type, prev, curr.mIn);
      prev = curr.mOut;
    }
  }
}

void MainConnMap::add(Type type, SFPNode* src, SFPNode* dst) {
  if (src && dst) {
    mMap[src].mNext[dst] |= type;
    mMap[dst].mPrev[src] |= type;
  }
}

void MainConnMap::calculate() {
  for (const auto& srcPair : mMap) {
    SFPNode* src = srcPair.first;
    const auto& srcInfo = srcPair.second;
    size_t outCount = srcInfo.mNext.size();
    for (const auto& dstPair : srcInfo.mNext) {
      SFPNode* dst = dstPair.first;
      Type type = dstPair.second;
      size_t inCount = getInCount(dst);
      addLink(type, src, dst, outCount, inCount);
    }
  }
}


void MainConnMap::applyConn(const ConnTool &conn) const {
  for (const Link& link : mList) {
    conn(link.mSrc, link.mDst, link.mSrcID, link.mDstID, link.mType);
  }
}

void MainConnMap::addToIDMap(const FUNC_ADD_IDMAP &func) const {
  for (const Link& link : mList) {
    func(link.mDst, link.mSrcID);
  }
}

void MainConnMap::addLink(Type type, SFPNode* src, SFPNode* dst,
                          size_t srcOut, size_t dstIn) {
  Link link;
  link.mSrc = src;
  link.mDst = dst;

  if (srcOut == 1) {
    link.mSrcID = ID_TO_NEXT_FULL;
  } else if (srcOut == 2) {
    // Note: only support P/R div, not support M/S div
    link.mSrcID = isRecord(type) ? ID_TO_NEXT_RECORD : ID_TO_NEXT_PREVIEW;
  }

  if (dstIn == 1) {
    link.mDstID = ID_TO_NEXT_FULL;
  } else if (dstIn == 2) {
    // Note: only support M/S merge, not support P/R merge
    link.mDstID = isSlave(type) ? ID_TO_NEXT_SLAVE : ID_TO_NEXT_FULL;
  }

  mList.push_back(link);
}

size_t MainConnMap::getInCount(SFPNode* target) const {
  size_t count = 0;
  auto it = mMap.find(target);
  if (it != mMap.end()) {
    count = it->second.mPrev.size();
  }
  return count;
}

bool MainConnMap::isRecord(Type type) {
  return (type & TYPE_R) && !(type & TYPE_P);
}

bool MainConnMap::isSlave(Type type) {
  return (type & TYPE_2) && !(type & TYPE_1);
}

}  // namespace NSTopology

using NSTopology::xadd;
using NSTopology::Group;

bool Topology::init(const Config& cfg) {
  bool ret = false;
  if (mState == STATE::IDLE) {
    mCfg = cfg;
    ret = refineConfig() &&
          setupDiv() &&
          setupTopology() &&
          setupMainNodePath() &&
          setupStreamPath();
    mState = ret ? STATE::READY : STATE::FAIL;
  }
  return ret;
}

void Topology::uninit() {
  mState = STATE::IDLE;
}

void Topology::print() const {
  PPUtil::AutoLog log(MAKE_PRINTER_I());
  print(log, "Topology: ");
}

bool Topology::applyNodeConn(const FUNC_CONN_NODE& func) const {
  bool ret = false;
  if (mState == STATE::READY && func) {
    ConnTool conn(func);
    connRoot(conn);
    connHelper(conn);
    connMain(conn);
    connSubGroup(conn);
    connDepth(conn);
    connEIS(conn);
    connAsync(conn);
    connPTPI(conn);
    ret = true;
  }
  return ret;
}

bool Topology::applyStreamConn(const FUNC_CONN_STREAM& func) const {
  bool ret = false;
  if (mState == STATE::READY && func) {
    struct {
      IOStreamType stream;
      const NODE_LIST& path;
    } streamTable[] = {
      { IOStreamType::PREVIEW,        mStreamPreview  },
      { IOStreamType::PREVIEW_EXT,    mStreamPreview  },
      { IOStreamType::RECORD,         mStreamRecord   },
      { IOStreamType::RECORD_EXT,     mStreamRecord   },
      { IOStreamType::FD,             mStreamFD       },
      { IOStreamType::IMG3O,          mStreamImg3o    },
      { IOStreamType::PHYSICAL,       mStreamPhy      },
      { IOStreamType::PREVIEW_2,      mStreamPreview2 },
      { IOStreamType::PREVIEW_2_EXT,  mStreamPreview2 },
      { IOStreamType::RECORD_2,       mStreamRecord2  },
      { IOStreamType::RECORD_2_EXT,   mStreamRecord2  },
      { IOStreamType::FD_2,           mStreamFD2      },
      { IOStreamType::IMG3O_2,        mStreamImg3o2   },
      { IOStreamType::PHYSICAL_2,     mStreamPhy2     },
      { IOStreamType::ASYNC,          mStreamAsync    },
      { IOStreamType::APP_DEPTH,      mStreamAppDepth },
      { IOStreamType::EARLY_VSS,      mStreamVSSEarly },
    };
    for (const auto& entry : streamTable) {
      if (!entry.path.empty()) {
        func(entry.stream, entry.path);
      }
    }
    ret = true;
  }
  return ret;
}

bool Topology::configNodeStreamMap(const FUNC_ADD_NODE_STREAM& func) const {
  bool ret = false;
  if (mState == STATE::READY && func) {
    std::set<SFPNode*> filterSet { mCfg.mApp.P().mIn, mCfg.mApp.R().mIn};
    struct {
      IOStreamType stream;
      const NODE_LIST& path;
    } streamTable[] = {
      { IOStreamType::PREVIEW,        mStreamPreview  },
      { IOStreamType::RECORD,         mStreamRecord   },
    };
    for (const auto& entry : streamTable) {
      if (!entry.path.empty()) {
        for (auto it = entry.path.rbegin(), end = entry.path.rend();
                                                  it != end; ++it) {
          if (filterSet.count(*it)) {
            continue;
          }
          func(*it, entry.stream);
          break;
        }
      }
    }
    ret = true;
  }
  return ret;
}

bool Topology::configHandleMap(const FUNC_ADD_IDMAP& func) const {
  bool ret = false;
  if (func) {
    mMainConnMap.addToIDMap(func);
  }
  return ret;
}

void Topology::configHelperMap(const FUNC_ADD_IDMAP& func) const {
  struct {
    const TwinNode* twin;
    DataID dataID;
  } table[] = {
    { &mCfg.mP2A,   ID_P2G_TO_HELPER },
    { &mCfg.mBokeh, ID_BOKEH_TO_HELPER },
    { &mCfg.mVMDP,  ID_VMDP_TO_HELPER },
    { &mCfg.mWarp,  ID_WARP_TO_HELPER },
    { &mCfg.mApp,   ID_APP_TO_HELPER },
  };
  for (const auto& e : table) {
    if (e.twin) {
      func(e.twin->getInA(), e.dataID);
      func(e.twin->getInB(), e.dataID);
    }
  }
}

bool Topology::refineConfig() {
  bool ret = true;

  if (mCfg.mUseSMVR) {
    mCfg.mDepth.clear();
    mCfg.mEIS.clear();
    mCfg.mTPI_Async.clear();
  }

  if (!mCfg.mP2A) {
    ret = false;
  }

  return ret;
}

bool Topology::setupDiv() {
  bool ret = true;
  DivUsage::DivUsageType type = DivUsage::DivUsageType::NONE;
  if (mCfg.mUseSMVR) {
    type = DivUsage::DivUsageType::NONE;
  } else if (mCfg.mP2A.isTwoNode_PR()) {
    type = DivUsage::DivUsageType::PR_BEFORE_P2;
  } else if (mCfg.mBokeh.isTwoNode() || mCfg.mTPI.isTwoNode()) {
    type = DivUsage::DivUsageType::PR_AFTER_P2;
  } else if (mCfg.mVMDP.isTwoNode()) {
    type = DivUsage::DivUsageType::PR_AFTER_TPI;
  } else if (mCfg.mWarp.isTwoNode()) {
    type = mCfg.mVMDP.isOneNode_PR() ?
                        DivUsage::DivUsageType::PR_AFTER_VMDP
                        : DivUsage::DivUsageType::PR_AFTER_P2;
  } else if (mCfg.mApp.isTwoNode()) {
    type = mCfg.mWarp.isOneNode_PR() ?
                        DivUsage::DivUsageType::PR_AFTER_WARP
                        : DivUsage::DivUsageType::PR_AFTER_P2;
  }
  isTwoP2_MS = mCfg.mP2A.isTwoNode_MS() ? true : false;
  setupDivNode(type);
  mDivUsage = DivUsage(type);
  return ret;
}

void Topology::setupDivNode(DivUsage::DivUsageType type) {
  switch (type) {
    case DivUsage::DivUsageType::PR_AFTER_P2:
      mDivNode = in(mCfg.mP2A.P());
      break;
    case DivUsage::DivUsageType::PR_AFTER_TPI:
      mDivNode = in(mCfg.mTPI.P());
      break;
    case DivUsage::DivUsageType::PR_AFTER_VMDP:
      mDivNode = in(mCfg.mVMDP.P());
      break;
    case DivUsage::DivUsageType::PR_AFTER_WARP:
      mDivNode = in(mCfg.mWarp.P());
      break;
    default:
      mDivNode = nullptr;
      break;
  }
}

bool Topology::setupTopology() {
  bool ret = true;

  auto P2A_M = mCfg.mP2A.M();
  auto P2A_S = mCfg.mP2A.S();
  auto P2A_P = mCfg.mP2A.P();
  auto P2A_R = mCfg.mP2A.R();
  auto BOKEH_P = mCfg.mBokeh.P();
  auto BOKEH_R = mCfg.mBokeh.R();
  auto TPI_P = mCfg.mTPI.P();
  auto TPI_R = mCfg.mTPI.R();
  auto VMDP_P = mCfg.mVMDP.P();
  auto VMDP_R = mCfg.mVMDP.R();
  auto WARP_P = mCfg.mWarp.P();
  auto WARP_R = mCfg.mWarp.R();
  auto APP_P = mCfg.mApp.P();
  auto APP_R = mCfg.mApp.R();

  auto DEPTH = mCfg.mDepth.toGroup();
  auto ASYNC = mCfg.mTPI_Async.toGroup();

  if (mCfg.mUseSMVR) {
    xadd<Group>({ mPreview, mRecord, mFD, mImg3o }, { P2A_P });
  } else if (isTwoP2_MS) {
    xadd<Group>({ mPreview },    { P2A_M, BOKEH_P, TPI_P, VMDP_P, WARP_P });
    xadd<Group>({ mRecord },     { P2A_M, BOKEH_R, TPI_R, VMDP_R, WARP_R });
    xadd<Group>({ mFD, mPhy, mImg3o },   { P2A_M });
    xadd<Group>({ mPreview2 },   { P2A_S, BOKEH_P, TPI_P, VMDP_P, WARP_P });
    xadd<Group>({ mRecord2 },    { P2A_S, BOKEH_R, TPI_R, VMDP_R, WARP_R });
    xadd<Group>({ mFD2, mPhy2, mImg3o2 }, { P2A_S });
  } else {
    xadd<Group>({ mPreview },    { P2A_P, BOKEH_P, TPI_P, VMDP_P, WARP_P,
                                   APP_P });
    xadd<Group>({ mRecord },     { P2A_R, BOKEH_R, TPI_R, VMDP_R, WARP_R,
                                   APP_R });
    xadd<Group>({ mPhy },        { P2A_P, TPI_P, VMDP_P});
    xadd<Group>({ mFD, mImg3o },         { P2A_P });
  }

  xadd<Group>({ mAppDepth },     { DEPTH });
  xadd<Group>({ mAsync },        { ASYNC });
  return ret;
}

bool Topology::setupStreamPath() {
  bool ret = true;

  mStreamPreview  = toStreamPath(mPreview);
  mStreamPreview2 = toStreamPath(mPreview2);
  mStreamRecord   = toStreamPath(mRecord);
  mStreamRecord2  = toStreamPath(mRecord2);
  mStreamFD       = toStreamPath(mFD);
  mStreamFD2      = toStreamPath(mFD2);
  mStreamImg3o    = toStreamPath(mImg3o);
  mStreamImg3o2   = toStreamPath(mImg3o2);
  mStreamPhy      = toStreamPath(mPhy);
  mStreamPhy2     = toStreamPath(mPhy2);

  mStreamAppDepth = toStreamPath(mAppDepth);
  mStreamAsync    = toStreamPath(mAsync);
  if (mCfg.mNeedEarlyVSS) {
    mStreamVSSEarly = parseEarlyVSS(mStreamRecord);
  }
  return ret;
}

bool Topology::setupMainNodePath() {
  // Only config preview/record as main path
  // - FD/PHY should be subset of preview node path
  // - ASYNC should be functional path

  bool ret = true;
  mMainConnMap.add(MainConnMap::TYPE_P_1, mPreview);
  mMainConnMap.add(MainConnMap::TYPE_P_2, mPreview2);
  mMainConnMap.add(MainConnMap::TYPE_R_1, mRecord);
  mMainConnMap.add(MainConnMap::TYPE_R_2, mRecord2);
  mMainConnMap.calculate();

  return ret;
}

void Topology::connRoot(const ConnTool& conn) const {
  auto ROOT = mCfg.mRoot.get();
  auto PTPI = in(mCfg.mPTPI.P());
  auto P2A_A = mCfg.mP2A.getInA();
  auto P2A_B = mCfg.mP2A.getInB();
  auto DEPTH = mCfg.mDepth.get();
  auto EIS = mCfg.mEIS.get();
  conn(ROOT, P2A_A, ID_ROOT_TO_P2G_A, ID_ROOT_TO_P2G);
  conn(ROOT, P2A_B, ID_ROOT_TO_P2G_B, ID_ROOT_TO_P2G);
  conn(ROOT, EIS, ID_ROOT_TO_EIS);
  conn(ROOT, DEPTH, ID_ROOT_TO_DEPTH);
  conn(ROOT, PTPI, ID_ROOT_TO_PRETPI);
}

void Topology::connHelper(const ConnTool& conn) const {
  auto HELPER = mCfg.mHelper.get();
  auto DEPTH = mCfg.mDepth.get();
  struct {
    const TwinNode* twin;
    DataID dataID;
  } table[] = {
    { &mCfg.mP2A,   ID_P2G_TO_HELPER },
    { &mCfg.mBokeh, ID_BOKEH_TO_HELPER },
    { &mCfg.mVMDP,  ID_VMDP_TO_HELPER },
    { &mCfg.mWarp,  ID_WARP_TO_HELPER },
    { &mCfg.mApp,   ID_APP_TO_HELPER },
  };
  for (const auto& e : table) {
    if (e.twin) {
      conn(e.twin->getOutA(), HELPER, e.dataID, e.dataID);
      conn(e.twin->getOutB(), HELPER, e.dataID, e.dataID);
    }
  }
  conn(DEPTH, HELPER, ID_DEPTH_TO_HELPER, ID_DEPTH_TO_HELPER);
}

void Topology::connMain(const ConnTool& conn) const {
  mMainConnMap.applyConn(conn);
}

void Topology::connSubGroup(const ConnTool& conn) const {
  mCfg.mP2A.applyConn(conn);
  mCfg.mTPI.applyConn(conn);
  mCfg.mPTPI.applyConn(conn);
}

void Topology::connDepth(const ConnTool& conn) const {
  auto DEPTH = mCfg.mDepth.get();
  auto BOKEH_P = in(mCfg.mBokeh.P());
  auto P2A_A = mCfg.mP2A.getInA();
  auto P2A_B = mCfg.mP2A.getInB();
  auto TPI_P = in(mCfg.mTPI.P());

  if (mCfg.mILBokeh) {
    conn(DEPTH, P2A_A, ID_DEPTH_TO_P2G_A, ID_DEPTH_TO_P2G);
    conn(DEPTH, P2A_B, ID_DEPTH_TO_P2G_B, ID_DEPTH_TO_P2G);
  } else if (!mCfg.mBokeh.isTwoNode()) {
    conn(DEPTH, BOKEH_P, ID_DEPTH_TO_BOKEH, SEQ);
  }

  if (!mCfg.mTPI.isTwoNode()) {
    conn(DEPTH, TPI_P, ID_DEPTH_TO_VENDOR, ID_DEPTH_TO_VENDOR, SEQ);
  }
}

void Topology::connEIS(const ConnTool& conn) const {
  auto EIS = mCfg.mEIS.get();
  auto P2A_P = in(mCfg.mP2A.P());
  auto P2A_R = in(mCfg.mP2A.R());
  auto WARP_P = in(mCfg.mWarp.P());
  auto WARP_R = in(mCfg.mWarp.R());

  if (mCfg.mUseInEIS) {
    conn(EIS, P2A_P, ID_EIS_TO_P2G_P, ID_EIS_TO_P2G);
    conn(EIS, P2A_R, ID_EIS_TO_P2G_R, ID_EIS_TO_P2G);
  } else {
    conn(EIS, WARP_P, ID_EIS_TO_WARP_P, ID_EIS_TO_WARP);
    conn(EIS, WARP_R, ID_EIS_TO_WARP_R, ID_EIS_TO_WARP);
    conn(P2A_P, EIS, ID_P2A_TO_EIS);
  }
}

void Topology::connAsync(const ConnTool& conn) const {
  auto HELPER = mCfg.mHelper.get();
  auto ASYNC = mCfg.mTPI_Async.get();
  conn(HELPER, ASYNC, ID_HELPER_TO_ASYNC);
  conn(ASYNC, HELPER, ID_ASYNC_TO_HELPER);
}

void Topology::connPTPI(const ConnTool& conn) const {
  auto PTPI = out(mCfg.mPTPI.P());
  auto P2A_A = mCfg.mP2A.getInA();
  auto P2A_B = mCfg.mP2A.getInB();
  auto WARP_P = out(mCfg.mWarp.P());
  auto WARP_R = out(mCfg.mWarp.R());
  auto EIS = mCfg.mEIS.get();
  auto HELPER = mCfg.mHelper.get();
  conn(PTPI, P2A_A, ID_ROOT_TO_P2G_A, ID_ROOT_TO_P2G);
  conn(PTPI, P2A_B, ID_ROOT_TO_P2G_B, ID_ROOT_TO_P2G);
  if (mCfg.mUsePreTPINonInlineEIS) {
    conn(PTPI, WARP_P, ID_PRETPI_TO_WARP_P, ID_PRETPI_TO_WARP);
    conn(PTPI, WARP_R, ID_PRETPI_TO_WARP_R, ID_PRETPI_TO_WARP);
  }

  // check MTK SAT enabled
  if (mCfg.mUseMtkSat) {
    conn(PTPI, EIS, ID_PRETPI_TO_EIS);
    conn(PTPI, HELPER, ID_PRETPI_TO_HELPER);
  }
}

Topology::NODE_LIST Topology::toStreamPath(const GROUP_LIST& groups) {
  NODE_LIST nodes;
  for (const Group& group : groups) {
    nodes.push_back(group.mIn);
  }
  return nodes;
}

Topology::NODE_LIST Topology::parseEarlyVSS(const NODE_LIST& others) {
  NODE_LIST nodes;
  if (mDivNode != nullptr) {
    for (const auto& node : others) {
      nodes.push_back(node);
      if (mDivNode == node) {
        break;
      }
    }
  }
  return nodes;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
