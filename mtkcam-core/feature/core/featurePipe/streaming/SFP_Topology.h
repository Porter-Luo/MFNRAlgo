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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_SFP_TOPOLOGY_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_SFP_TOPOLOGY_H_

#include <array>
#include <list>
#include <map>

#include "StreamingFeatureNode.h"
#include "DivUsage.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

namespace NSTopology {

template <typename T> using FUNC = std::function<T>;
using NODE_LIST = std::list<SFPNode*>;
class Group;
using GROUP_T = Group;
using GROUP_LIST = std::list<GROUP_T>;

enum class TwinUsage {
  NOT_USE,
  ONE_NODE_P_ONLY,
  ONE_NODE_R_ONLY,
  ONE_NODE_P_R,
  TWO_NODE_P_R,
  TWO_NODE_M_S,
};

inline const char* toStr(const char* str) {
  return str ? str : "";
}

inline const char* toName(TwinUsage usage) {
#pragma push_macro("CASE")
#define CASE(name) case TwinUsage::name: return #name;
  switch (usage) {
    CASE(NOT_USE);
    CASE(ONE_NODE_P_ONLY);
    CASE(ONE_NODE_R_ONLY);
    CASE(ONE_NODE_P_R);
    CASE(TWO_NODE_P_R);
    CASE(TWO_NODE_M_S);
    default:  return "unknown";
  }
#pragma pop_macro("CASE")
}


class Group {
 public:
  Group();
  Group(SFPNode* in, SFPNode* out);
  operator bool() const;
  bool isValid() const;
  bool isOneNode() const;
 public:
  SFPNode* mIn = NULL;
  SFPNode* mOut = NULL;
};

class ConnTool {
 public:
  static constexpr ConnectionType DIRECT = CONNECTION_DIRECT;
  static constexpr ConnectionType SEQ = CONNECTION_SEQUENTIAL;

  using FUNC_CONN_NODE = FUNC<void(SFPNode&, SFPNode&, DataID, DataID,
                                   ConnectionType)>;

 public:
  explicit ConnTool(const FUNC_CONN_NODE& func);
  void operator()(SFPNode* src, SFPNode* dst, DataID srcID, DataID dstID,
                  ConnectionType conn = DIRECT) const;
  void operator()(SFPNode* src, SFPNode* dst, DataID id,
                  ConnectionType conn = DIRECT) const;

 private:
  FUNC_CONN_NODE mConn;
};

class FuncNode {
 public:
  FuncNode();
  explicit FuncNode(SFPNode* node, bool use = true);
  void clear();
  explicit operator bool() const;
  SFPNode* get() const;
  Group toGroup() const;

  template <typename Log>
  void print(Log& log, const char* name) const {
    if (mUse) {
      log.print("%s(%d:%s)",
                name ? name : "", mUse, mNode ? mNode->getName() : "null");
    }
  }

 private:
  SFPNode* mNode = NULL;
  bool mUse = false;
};

class TwinNode {
 public:
  TwinNode();
  TwinNode(SFPNode* node, TwinUsage usage);
  TwinNode(SFPNode* nodeA, SFPNode* nodeB, TwinUsage usage);
  TwinNode(const Group& group, TwinUsage usage);
  TwinNode(const Group& groupA, const Group& groupB, TwinUsage usage);

  explicit operator bool() const;

  bool isValid() const;
  bool isOneNode() const;
  bool isOneNode_PR() const;
  bool isTwoNode() const;
  bool isTwoNode_MS() const;
  bool isTwoNode_PR() const;
  bool isUseA() const;
  bool isUseB() const;

  SFPNode* getInA() const;
  SFPNode* getInB() const;
  SFPNode* getOutA() const;
  SFPNode* getOutB() const;
  Group P() const;
  Group R() const;
  Group M() const;
  Group S() const;

  template <typename Log>
  void print(Log& log, const char* name) const {
    log.print("%s(A/B/Usage: %d/%d/%s -> %d/%d/%s)",
              toStr(name), mCfgA.isValid(), mCfgB.isValid(), toName(mCfgUsage),
              mGroupA.isValid(), mGroupB.isValid(), toName(mUsage));
  }

 private:
  void config(const Group& groupA, const Group& groupB, TwinUsage usage);

 private:
  static bool isOneNode(TwinUsage usage);
  static bool isOneNode_PR(TwinUsage usage);
  static bool isTwoNode(TwinUsage usage);
  static bool isTwoNode_MS(TwinUsage usage);
  static bool isTwoNode_PR(TwinUsage usage);
  static bool isUseA(TwinUsage usage);
  static bool isUseB(TwinUsage usage);

 private:
  TwinUsage mCfgUsage = TwinUsage::NOT_USE;
  Group mCfgA;
  Group mCfgB;

  TwinUsage mUsage = TwinUsage::NOT_USE;
  Group mGroupA;
  Group mGroupB;
};

class TwinNode_P2A : public TwinNode {
 public:
  struct SubNodes {
    SFPNode* mP2A = NULL;
    SFPNode* mME = NULL;
    SFPNode* mDS = NULL;
    SFPNode* mDIP = NULL;
  };

 public:
  TwinNode_P2A();
  TwinNode_P2A(const SubNodes& sub, TwinUsage usage);
  TwinNode_P2A(const SubNodes& subA, const SubNodes& subB, TwinUsage usage);

  void applyConn(const ConnTool& conn) const;

 private:
  static Group toGroup(const SubNodes& sub);

 private:
  SubNodes mSubA;
  SubNodes mSubB;
};

class TwinNode_TPI : public TwinNode {
 public:
  struct SubNodes {
   public:
    SubNodes() {}
    template <typename T>
    explicit SubNodes(const T& list) : mNodes(list.begin(), list.end()) {}

   public:
    std::list<SFPNode*> mNodes;
  };

 public:
  TwinNode_TPI();
  TwinNode_TPI(const SubNodes& sub, TwinUsage usage);
  TwinNode_TPI(const SubNodes& subA, const SubNodes& subB, TwinUsage usage);

  void applyConn(const ConnTool& conn) const;

 private:
  static Group toGroup(const SubNodes& sub);

 private:
  SubNodes mSubA;
  SubNodes mSubB;
};

class Config {
 public:
  bool mUseSMVR = false;
  bool mUseInEIS = false;
  bool mUsePreTPINonInlineEIS = false;
  bool mUseGroupB = false;
  bool mNeedEarlyVSS = false;
  bool mILBokeh = false;
  bool mUseMtkSat = false;

  FuncNode mRoot;
  FuncNode mHelper;
  FuncNode mDepth;
  FuncNode mEIS;
  FuncNode mTPI_Async;

  TwinNode_P2A mP2A;
  TwinNode mBokeh;
  TwinNode_TPI mTPI;
  TwinNode_TPI mPTPI;
  TwinNode mVMDP;
  TwinNode mWarp;
  TwinNode mApp;

 public:
  template <typename Log>
  void print(Log& log) const {
    log.print("smvr=%d inlineEis=%d", mUseSMVR, mUseInEIS);

    mRoot.print(log, " root");
    mHelper.print(log, " helper");
    mDepth.print(log, " depth");
    mEIS.print(log, " eis");
    mTPI_Async.print(log, " async");

    mP2A.print(log, " p2a");
    mBokeh.print(log, " bokeh");
    mTPI.print(log, " tpi");
    mPTPI.print(log, " pretpi");
    mVMDP.print(log, " vmdp");
    mWarp.print(log, " warp");
  }
};

class MainConnMap {
 public:
  using Type = char;
  template <typename T> using FUNC = std::function<T>;
  using FUNC_ADD_IDMAP = FUNC<void(const SFPNode*, const DataID&)>;
  static constexpr Type TYPE_NONE = 0;
  static constexpr Type TYPE_P = 0x1 << 0;
  static constexpr Type TYPE_R = 0x1 << 1;
  static constexpr Type TYPE_1 = 0x1 << 2;
  static constexpr Type TYPE_2 = 0x1 << 3;
  static constexpr Type TYPE_P_1 = (TYPE_P | TYPE_1);
  static constexpr Type TYPE_P_2 = (TYPE_P | TYPE_2);
  static constexpr Type TYPE_R_1 = (TYPE_R | TYPE_1);
  static constexpr Type TYPE_R_2 = (TYPE_R | TYPE_2);

 public:
  void add(Type type, const GROUP_LIST& list);
  void add(Type type, SFPNode* src, SFPNode* dst);
  void calculate();
  void applyConn(const ConnTool &conn) const;
  void addToIDMap(const FUNC_ADD_IDMAP &func) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    if (prefix) log.print("%s", prefix);
    for (const Link& link : mList) {
      log.print("%s(%s) -> %s(%s)\n",
                link.mSrc ? link.mSrc->getName() : "null",
                toName(link.mSrcID),
                link.mDst ? link.mDst->getName() : "null",
                toName(link.mDstID));
    }
  }

 private:
  void addLink(Type type, SFPNode* src, SFPNode* dst,
               size_t srcOut, size_t dstIn);
  size_t getInCount(SFPNode* target) const;

  static bool isRecord(Type type);
  static bool isSlave(Type type);

 private:
  struct Entry {
    std::map<SFPNode*, Type> mPrev;
    std::map<SFPNode*, Type> mNext;
  };

  struct Link {
    SFPNode* mSrc = NULL;
    SFPNode* mDst = NULL;
    DataID mSrcID = ID_INVALID;
    DataID mDstID = ID_INVALID;
    ConnectionType mType = CONNECTION_DIRECT;
  };

 private:
  std::map<SFPNode*, Entry> mMap;
  std::list<Link> mList;
};

}  // namespace NSTopology

class Topology {
 public:
  typedef NSTopology::Config Config;
  typedef NSTopology::Group Group;
  typedef NSTopology::FuncNode FuncNode;
  typedef NSTopology::TwinNode TwinNode;
  typedef NSTopology::TwinNode_P2A TwinNode_P2A;
  typedef NSTopology::TwinNode_TPI TwinNode_TPI;
  typedef NSTopology::TwinUsage TwinUsage;

 private:
  template <typename T> using FUNC = std::function<T>;
  typedef NSTopology::NODE_LIST NODE_LIST;
  typedef NSTopology::GROUP_LIST GROUP_LIST;
  typedef NSTopology::ConnTool ConnTool;
  typedef NSTopology::MainConnMap MainConnMap;

 private:
  static constexpr ConnectionType SEQ = CONNECTION_SEQUENTIAL;

  using STREAM_ID = NextIO_Stream;
  using FUNC_CONN_NODE = ConnTool::FUNC_CONN_NODE;
  using FUNC_CONN_STREAM = FUNC<void(const STREAM_ID&, const NODE_LIST&)>;
  using FUNC_ADD_NODE_STREAM = FUNC<void(SFPNode*, const STREAM_ID&)>;
  using FUNC_ADD_IDMAP = MainConnMap::FUNC_ADD_IDMAP;

 public:
  bool init(const Config& cfg);
  void uninit();
  void print() const;
  bool applyNodeConn(const FUNC_CONN_NODE& func) const;
  bool applyStreamConn(const FUNC_CONN_STREAM& func) const;
  bool configNodeStreamMap(const FUNC_ADD_NODE_STREAM& func) const;
  bool configHandleMap(const FUNC_ADD_IDMAP& func) const;
  void configHelperMap(const FUNC_ADD_IDMAP& func) const;
  DivUsage getDivUsage() const { return mDivUsage;}
  template <typename Log>
  void print(Log& log, const char* prefix = "") const {
    auto printNode =
      [](Log& log, const char* prefix, const SFPNode* node) {
                   log.print("%s%s", prefix ? prefix : "",
                                     node ? node->getName() : "null");
        };

    if (prefix) log.print("%s", prefix);
    mCfg.print(log);
    log.print(" divUsage = %s", mDivUsage.Type2Name());
    mMainConnMap.print(log, " main conn:\n");
    log.printValidList(mStreamPreview,   "  preview",  printNode, "\n");
    log.printValidList(mStreamPreview2,  "  preview2", printNode, "\n");
    log.printValidList(mStreamRecord,    "  record",   printNode, "\n");
    log.printValidList(mStreamRecord2,   "  record2",  printNode, "\n");
    log.printValidList(mStreamFD,        "  fd",       printNode, "\n");
    log.printValidList(mStreamFD2,       "  fd2",      printNode, "\n");
    log.printValidList(mStreamImg3o,     "  3o",       printNode, "\n");
    log.printValidList(mStreamImg3o2,    " 3o2",       printNode, "\n");
    log.printValidList(mStreamPhy,       "  phy",      printNode, "\n");
    log.printValidList(mStreamPhy2,      "  phy2",     printNode, "\n");
    log.printValidList(mStreamAppDepth,  "  appDepth", printNode, "\n");
    log.printValidList(mStreamAsync,     "  async",    printNode, "\n");
    log.printValidList(mStreamVSSEarly,  "  vss",      printNode, "\n");
  }

 private:
  bool refineConfig();
  bool setupDiv();
  void setupDivNode(DivUsage::DivUsageType type);
  bool setupTopology();
  bool setupMainNodePath();
  bool setupStreamPath();
  void addMainConn(MainConnMap::Type type, const NODE_LIST& list);
  void connRoot(const ConnTool& conn) const;
  void connHelper(const ConnTool& conn) const;
  void connMain(const ConnTool& conn) const;
  void connSubGroup(const ConnTool& conn) const;
  void connDepth(const ConnTool& conn) const;
  void connEIS(const ConnTool& conn) const;
  void connAsync(const ConnTool& conn) const;
  void connPTPI(const ConnTool& conn) const;
  NODE_LIST parseEarlyVSS(const NODE_LIST& others);

  static NODE_LIST toStreamPath(const GROUP_LIST& groups);

 private:
  enum STATE { IDLE, READY, FAIL };
  STATE mState = IDLE;

 private:
  Config mCfg;
  DivUsage mDivUsage = DivUsage();
  SFPNode* mDivNode = nullptr;
  bool isTwoP2_MS = false;

  MainConnMap mMainConnMap;

  GROUP_LIST mPreview;
  GROUP_LIST mPreview2;
  GROUP_LIST mRecord;
  GROUP_LIST mRecord2;
  GROUP_LIST mFD;
  GROUP_LIST mFD2;
  // from P2S Output
  GROUP_LIST mImg3o;
  GROUP_LIST mImg3o2;
  GROUP_LIST mPhy;
  GROUP_LIST mPhy2;
  GROUP_LIST mAppDepth;
  GROUP_LIST mAsync;

  NODE_LIST mStreamPreview;
  NODE_LIST mStreamPreview2;
  NODE_LIST mStreamRecord;
  NODE_LIST mStreamRecord2;
  NODE_LIST mStreamFD;
  NODE_LIST mStreamFD2;
  NODE_LIST mStreamImg3o;
  NODE_LIST mStreamImg3o2;
  NODE_LIST mStreamPhy;
  NODE_LIST mStreamPhy2;
  NODE_LIST mStreamAppDepth;
  NODE_LIST mStreamAsync;
  NODE_LIST mStreamVSSEarly;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_SFP_TOPOLOGY_H_
