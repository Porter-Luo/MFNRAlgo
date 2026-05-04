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

#define LOG_TAG "MtkCam/pipeline"
//
#include <errno.h>
#include <inttypes.h>
#include <stdint.h>
//
#include <algorithm>
#include <iomanip>
#include <ios>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
//
#include "MyUtils.h"
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineDAG.h"
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);


/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) do { if (cond) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...) do { if (cond) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...) do { if (cond) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...) do { if (cond) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...) do { if (cond) { MY_LOGE(__VA_ARGS__); } }while(0)
#define MY_LOGF_IF(cond, ...) do { if (cond) { MY_LOGF(__VA_ARGS__); } }while(0)


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
namespace {
class PipelineDAGImp
    : public IPipelineDAG {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    friend  class IPipelineDAG;
 public:
    struct NodeObj_T {
        NodeId_T        id = 0;
    };
    struct NodeWithAdj_T {
        NodeObj_T       mNode;
        NodeIdSetT      mInAdj;   //  In adjacent set
        NodeIdSetT      mOutAdj;  // Out adjacent set
    };

    using Map_T = std::map<NodeId_T, NodeWithAdj_T>;

 protected:             // Data Members.
    mutable std::mutex  mMutex;
    NodeIdSetT          mRootIds;
    Map_T               mNodesVec;
    mutable ToposortT   mToposort;  // topological sort

 private:   // Operations.
    auto    findPathBFS(
                NodeId_T id,
                NodeIdSetT& checkList,
                std::shared_ptr<IPipelineDAG> newDAG) const
              -> int;

    auto    checkListDFS(
                NodeId_T id,
                NodeIdSetT& checkList) const
              -> int;

    template <class T>
    static
    auto    evaluateToposort(
                Map_T const& dag,
                T& rToposort)
              -> int;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineDAG Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Operations.
    auto    clone() const -> IPipelineDAG* override;

    auto    clone(NodeIdSetT const& ids) const -> IPipelineDAG* override;

    auto    addNode(NodeId_T id) -> int override;

    auto    removeNode(NodeId_T id) -> int override;

    auto    addEdge(NodeId_T id_src, NodeId_T id_dst) -> int override;

    auto    removeEdge(NodeId_T id_src, NodeId_T id_dst) -> int override;

    auto    setRootNode(NodeIdSetT roots) -> int override;

    auto    toStrings() const -> std::vector<std::string> override;
    auto    dump() const -> void override;

 public:    // Attributes.
    auto    getRootNodeSet() const -> NodeIdSetT override;

    auto    getEdges() const -> std::vector<NodeEdgeT> override;

    auto    getNumOfNodes() const -> size_t override;

    auto    getInAdjacentNodes(NodeId_T id) const -> NodeIdSetT override;

    auto    getOutAdjacentNodes(NodeId_T id) const -> NodeIdSetT override;

    auto    getNodesAndPathsForNewDAG(
                NodeIdSetT& orphanNodes,
                NodeIdSetT& checkList,
                std::shared_ptr<IPipelineDAG> newDAG) const
              -> int override;

    auto    getOrphanNodes(
                NodeIdSetT& orphanNodes,
                NodeIdSetT& connectedNodes) const
              -> int override;

    auto    getToposort() const -> ToposortT const& override;
};
};  // namespace


/******************************************************************************
 *
 ******************************************************************************/
auto
IPipelineDAG::
create() -> std::shared_ptr<IPipelineDAG> {
    return std::make_shared<PipelineDAGImp>();
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
clone() const -> IPipelineDAG* {
    PipelineDAGImp *tmp = new PipelineDAGImp;
    tmp->mRootIds = mRootIds;
    tmp->mNodesVec = mNodesVec;
    return tmp;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
clone(NodeIdSetT const& ids) const -> IPipelineDAG* {
    PipelineDAGImp *ndag;
    std::vector<NodeId_T> vDirty;
    //
    vDirty.reserve(mNodesVec.size()-ids.size());
    //
    //  Scan to determine the dirty set.
    for (auto const& v : mNodesVec) {
        NodeId_T const nodeId = v.first;
        if  ( 0 == ids.count(nodeId) ) {
            // Add this node to dirty
            // if it is not specified within the given set.
            vDirty.push_back(nodeId);
            for (auto id : mRootIds) {
                if ( id == nodeId ) {
                    MY_LOGE(
                        "RootId:%#" PRIxPTR " is not specified "
                        "within the given set", id);
                    return NULL;
                }
            }
        }
    }
    //
    //  Check the given set of nodes is a subset of the original DAG.
    if ( mNodesVec.size() != vDirty.size() + ids.size() ) {
        MY_LOGE(
            "The given set is not a subset of the original DAG..."
            "#Original:%zu #Dirty:%zu #Given:%zu",
            mNodesVec.size(), vDirty.size(), ids.size());
        return NULL;
    }
    ndag = new PipelineDAGImp;
    ndag->mRootIds = mRootIds;
    ndag->mNodesVec = mNodesVec;
    //
    if ( ndag ) {
        //  Remove all of un-specified nodes from the newly-cloned dag.
        for (auto const v : vDirty) {
            ndag->removeNode(v);
        }
    }
    return ndag;
}


/******************************************************************************
 *Add a node into DAG; if memory is not enough, return failure
 ******************************************************************************/
auto
PipelineDAGImp::
addNode(NodeId_T id) -> int {
    NodeObj_T tmpNode{.id = id};
    mNodesVec.emplace(id, NodeWithAdj_T{.mNode = std::move(tmpNode)});
    return 0;
}


/******************************************************************************
 *Remove a node from DAG; if remove a non exist node, return failure
 ******************************************************************************/
auto
PipelineDAGImp::
removeNode(NodeId_T id) -> int {
    auto it = mNodesVec.find(id);
    if (it == mNodesVec.end()) {
        MY_LOGE("The node of id %" PRIxPTR " does not exist", id);
        return -ENOENT;
    }
    //
    auto itRoot = mRootIds.begin();
    while (itRoot != mRootIds.end()) {
        if (id == (*itRoot)) {
            MY_LOGD("erase root node: id = %#" PRIxPTR " ", id);
            itRoot = mRootIds.erase(itRoot);
        } else {
            itRoot++;
        }
    }
    //
    PipelineDAGImp::NodeIdSetT *rmSet;
    // remove in adjacent nodes of deleted node
    rmSet = &(it->second.mInAdj);
    for (auto v : *rmSet) {
        mNodesVec.at(v).mOutAdj.erase(id);
    }
    // remove out adjacent nodes of deleted node
    rmSet = &(it->second.mOutAdj);
    for (auto v : *rmSet) {
        mNodesVec.at(v).mInAdj.erase(id);
    }
    mNodesVec.erase(it);

    return 0;
}


/*******************************************************************************
 *Add an edge into DAG; if memory is not enough, return failure
 *******************************************************************************/
auto
PipelineDAGImp::
addEdge(NodeId_T id_src, NodeId_T id_dst) -> int {
    // Ensure both nodes exist
    auto srcIt = mNodesVec.find(id_src);
    if (srcIt == mNodesVec.end()) {
        MY_LOGE("Node does not exist - Src ID:%#" PRIxPTR "", id_src);
        return -ENOENT;
    }

    auto dstIt = mNodesVec.find(id_dst);
    if (dstIt == mNodesVec.end()) {
        MY_LOGE("Node does not exist - Dst ID:%#" PRIxPTR "", id_dst);
        return -ENOENT;
    }

    // Ensure that each edge only be added once
    MY_LOGF_IF(0 < srcIt->second.mOutAdj.count(id_dst), "Edge exists");
    MY_LOGF_IF(0 < dstIt->second.mInAdj.count(id_src), "Edge exists");
    srcIt->second.mOutAdj.emplace(id_dst);
    dstIt->second.mInAdj.emplace(id_src);

    return 0;
}


/******************************************************************************
 *Remove an edge from DAG; if the edge does not exist, return failure
 ******************************************************************************/
auto
PipelineDAGImp::
removeEdge(NodeId_T id_src, NodeId_T id_dst) -> int {
    auto srcIt = mNodesVec.find(id_src);
    if (srcIt == mNodesVec.end()) {
        MY_LOGE("Node does not exist - Src ID:%#" PRIxPTR "", id_src);
        return -ENOENT;
    }
    srcIt->second.mOutAdj.erase(id_dst);

    auto dstIt = mNodesVec.find(id_dst);
    if (dstIt == mNodesVec.end()) {
        MY_LOGE("Node does not exist - Dst ID:%#" PRIxPTR "", id_dst);
        return -ENOENT;
    }
    dstIt->second.mInAdj.erase(id_src);

    return 0;
}


/******************************************************************************
 *set certain node to root node; if the node does not exist, return failure
 ******************************************************************************/
auto
PipelineDAGImp::
setRootNode(NodeIdSetT roots) -> int {
    if (roots.empty()) {
        MY_LOGE("Input error, roots.size() == %zu", roots.size());
        return -EINVAL;
    }
    for (auto nodeId : roots) {
        if (0 == mNodesVec.count(nodeId)) {
            MY_LOGE("Node does not exist, RootNode ID:%#" PRIxPTR "", nodeId);
            return -ENOENT;
        }
    }
    mRootIds = std::move(roots);
    return 0;
}


/******************************************************************************
 *get root node of a DAG
 ******************************************************************************/
auto
PipelineDAGImp::
getRootNodeSet() const -> NodeIdSetT {
    return mRootIds;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
getEdges() const -> std::vector<NodeEdgeT> {
    std::vector<NodeEdgeT> result;
    for (auto const& v : mNodesVec) {
        auto const& currentNode = v.second;
        for (auto const o : currentNode.mOutAdj) {
            result.push_back(NodeEdgeT{.src = v.first, .dst = o});
        }
    }
    return result;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
getNumOfNodes() const -> size_t {
    return mNodesVec.size();
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
getInAdjacentNodes(NodeId_T id) const -> NodeIdSetT {
    auto it = mNodesVec.find(id);
    if (it == mNodesVec.end()) {
        MY_LOGE("Node does not exist\nID:%" PRIxPTR "", id);
        return NodeIdSetT();
    }

    auto const &tmp = it->second;
    return tmp.mInAdj;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
getOutAdjacentNodes(NodeId_T id) const -> NodeIdSetT {
    auto it = mNodesVec.find(id);
    if (it == mNodesVec.end()) {
        MY_LOGE("Node does not exist\nID:%" PRIxPTR "", id);
        return NodeIdSetT();
    }

    auto const &tmp = it->second;
    return tmp.mOutAdj;
}


/******************************************************************************
 *
 ******************************************************************************/
template <class T>
auto
PipelineDAGImp::
evaluateToposort(
    Map_T const& dag,
    T& rToposort)
  -> int {
    enum {
        NOT_VISIT,
        VISITED,
        SORTED,
    };

    struct DFS {
        static
        int
        run(
            Map_T const& dag,
            NodeId_T const id,
            std::map<NodeId_T, int>& visit,
            T& rToposort) {
            auto itVisit = visit.find(id);
            if (itVisit == visit.end()) {
                MY_LOGE("nodeId:%#" PRIxPTR " not found @ visit", id);
                return -ENODEV;
            }
            //
            switch (itVisit->second) {
            case SORTED:
                return 0;
            case VISITED:
                MY_LOGE("CYCLE EXIST");
                return -1;
            default:
                break;
            }
            //
            itVisit->second = VISITED;
            auto itDag = dag.find(id);
            if (itDag != dag.end()) {
                NodeIdSetT const& outAdj = itDag->second.mOutAdj;
                for (auto const o : outAdj) {
                    if  ( 0 != DFS::run(dag, o, visit, rToposort) ) {
                        return -1;
                    }
                }
                //
                itVisit->second = SORTED;
                rToposort.push_front(itDag->second.mNode.id);
            }
            return 0;
        }
    };

    std::map<NodeId_T, int> visit;
    for (auto const& v : dag) {
        visit.emplace(v.first, NOT_VISIT);
    }
    //
    for (auto v : visit) {
        if ( NOT_VISIT == v.second ) {
            NodeId_T const nodeId = v.first;
            if  ( 0 != DFS::run(dag, nodeId, visit, rToposort) ) {
                rToposort.clear();
                return -1;
            }
        }
    }
    //
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
getToposort() const -> ToposortT const& {
    if ( mToposort.empty() ) {
        evaluateToposort(mNodesVec, mToposort);
    }
    return mToposort;
}


/******************************************************************************
 *Get IDs of nodes that are not reachable from root, return 0 as normal
 ******************************************************************************/
auto
PipelineDAGImp::
getOrphanNodes(
    NodeIdSetT& orphanNodes,
    NodeIdSetT& connectedNodes) const
  -> int {
    NodeIdSetT checkList;

    // check node exist from each root nodes
    for (auto nodeId : mRootIds) {
        if (0 > checkListDFS(nodeId, checkList)) {
            orphanNodes.clear();
            MY_LOGE("Accessing ID that does not exist");
            return -1L;
        }
    }
    for (auto const v : mNodesVec) {
        auto nodeId = v.first;
        if ( 0 == checkList.count(nodeId) ) {
            orphanNodes.emplace(nodeId);
        } else {
            connectedNodes.emplace(nodeId);
        }
    }
    return 0;
}


/******************************************************************************
 *DFS used only in getOrphanNodes()
 ******************************************************************************/
auto
PipelineDAGImp::
checkListDFS(NodeId_T id, NodeIdSetT& checkList) const
  -> int {
    auto it = mNodesVec.find(id);
    if (it == mNodesVec.end()) {
        MY_LOGE("NodeId=%#" PRIxPTR " does not exist", id);
        return -1L;
    }
    checkList.emplace(id);
    auto const& node = it->second;
    for (auto const o : node.mOutAdj) {
        if (0 > checkListDFS(o, checkList)) {
            return -1L;
        }
    }
    return 0;
}


/******************************************************************************
 * Use BFS to find path for node id, return -1L if no path found
 ******************************************************************************/
auto
PipelineDAGImp::
findPathBFS(
    NodeId_T id,
    NodeIdSetT& checkList,
    std::shared_ptr<IPipelineDAG> newDAG) const
  -> int {
    // Used for BFS
    std::queue<NodeId_T> queue;
    //
    // To keep track of the path
    std::map<NodeId_T, NodeId_T> parent;

    // insert initial node
    queue.push(id);
    // BFS
    while (!queue.empty()) {
        NodeIdSetT const& inAdj = mNodesVec.at(queue.front()).mInAdj;
        for (auto const inAdjId : inAdj) {
            // If it is inside checkList, it must be reachable from root
            if (0 < checkList.count(inAdjId)) {
                NodeId_T src = inAdjId;
                NodeId_T dst = queue.front();
                //
                // get path and node by traversing parant
                do {
                    auto const & node = mNodesVec.at(dst).mNode;
                    newDAG->addNode(node.id);
                    newDAG->addEdge(src, dst);
                    checkList.emplace(dst);
                    src = dst;
                    //
                    // test ending condition
                    if (dst != id) dst = parent.at(dst);
                } while (src != id);
                return 0;
            }
            // If it is not in checkList, add into queue to do BFS
            parent.emplace(inAdjId, queue.front());
            queue.push(inAdjId);
        }
        // Finish this node
        queue.pop();
    }
    return -1L;
}


/******************************************************************************
 * Sort vector by inAdj and call BFS, return -1L if no path found
 ******************************************************************************/
auto
PipelineDAGImp::
getNodesAndPathsForNewDAG(
    NodeIdSetT& orphanNodes,
    NodeIdSetT& checkList,
    std::shared_ptr<IPipelineDAG> newDAG) const
  -> int {
    std::vector<NodeWithAdj_T> nodesSortedByInAdj;
    nodesSortedByInAdj.reserve(orphanNodes.size());
    //
    // Sort orphanNodes by its in-coming nodes in ascending order.
    // In order to minimize number of nodes, we need to make all nodes
    // reachable from root in the new DAG.
    for (auto id : orphanNodes) {
        nodesSortedByInAdj.push_back(mNodesVec.at(id));
    }
    std::sort(nodesSortedByInAdj.begin(), nodesSortedByInAdj.end(),
        [](auto const& lhs, auto const& rhs){
            return lhs.mInAdj.size() < rhs.mInAdj.size();
        });

    // Do the algorithm with BFS
    for (auto const& v : nodesSortedByInAdj) {
        if (0 > findPathBFS(v.mNode.id, checkList, newDAG)) {
            MY_LOGE("No path found for node ID:%" PRIxPTR, v.mNode.id);
            return -1L;
        }
    }
    return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
toStrings() const -> std::vector<std::string> {
    std::vector<std::string> logs;
    logs.reserve(mNodesVec.size() + 2);
    //
    {
        std::ostringstream oss;
        oss << "Toposort:";
        for (auto const& v : mToposort) {
            oss << std::hex << std::showbase << ' ' << v;
        }
        logs.push_back(oss.str());
    }
    //
    {
        std::ostringstream oss;
        oss << "roots:";
        for (auto const& v : mRootIds) {
            oss << std::hex << std::showbase << ' ' << v;
        }
        logs.push_back(oss.str());
    }
    //
    for (auto const& v : mNodesVec) {
        auto const nodeId = v.first;
        auto const& node = v.second;
        //
        std::ostringstream oss;
        oss << std::hex << std::showbase
            << '[' << nodeId << ']';
        oss << " inAdj:";
        for (auto id : node.mInAdj) {
            oss << ' ' << id;
        }
        oss << " outAdj:";
        for (auto id : node.mOutAdj) {
            oss << ' ' << id;
        }
        logs.push_back(oss.str());
    }
    //
    return logs;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDAGImp::
dump() const -> void {
    auto logs = toStrings();
    for (auto const& log : logs) {
        CAM_ULOGMD("%s", log.c_str());
    }
}


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

