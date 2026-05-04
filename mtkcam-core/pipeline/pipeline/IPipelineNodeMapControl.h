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

#ifndef PIPELINE_PIPELINE_IPIPELINENODEMAPCONTROL_H_
#define PIPELINE_PIPELINE_IPIPELINENODEMAPCONTROL_H_
//
#include <inttypes.h>
#include <stdint.h>

#include <iomanip>
#include <ios>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>
//
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineNode.h"
#include "mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h"


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
class ContextNode {
 protected:
    NodeId_T                        mNodeId;
    std::shared_ptr<INodeActor>     mpNodeActor;

    std::map<StreamId_T, uint64_t>  mUsages;

    /**
     * Input Meta/Image Streams
     */
    std::set<StreamId_T>            mIMetaStreams;
    std::set<StreamId_T>            mIImageStreams;

    /**
     * Output Meta/Image Streams
     */
    std::set<StreamId_T>            mOMetaStreams;
    std::set<StreamId_T>            mOImageStreams;

 public:
    virtual ~ContextNode() = default;

    auto    dumpState(IPrinter& printer) -> void;

    auto    setNodeActor(std::shared_ptr<INodeActor>const& pNodeActor) -> void;
    auto    setImageUsage(StreamId_T streamId, uint64_t usage) -> void;
    auto    getImageUsage(StreamId_T streamId) const -> uint64_t;

    auto    getNodeId() const -> NodeId_T { return mNodeId; }
    auto    getNode() const -> std::shared_ptr<IPipelineNode> {
                return mpNodeActor->getNode();
            }
    auto    getNodeActor() const -> std::shared_ptr<INodeActor> {
                return mpNodeActor;
            }

    auto    setIMetaStreams(std::set<StreamId_T>&& streams) -> void;
    auto    setIImageStreams(std::set<StreamId_T>&& streams) -> void;
    auto    setOMetaStreams(std::set<StreamId_T>&& streams) -> void;
    auto    setOImageStreams(std::set<StreamId_T>&& streams) -> void;

    auto    getIMetaStreams() -> std::set<StreamId_T>const& {
                return mIMetaStreams;
            }
    auto    getIImageStreams() -> std::set<StreamId_T>const& {
                return mIImageStreams;
            }
    auto    getOMetaStreams() -> std::set<StreamId_T>const& {
                return mOMetaStreams;
            }
    auto    getOImageStreams() -> std::set<StreamId_T>const& {
                return mOImageStreams;
            }
};
using ContextNodeMapT = std::map<NodeId_T, std::shared_ptr<ContextNode>>;


};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // PIPELINE_PIPELINE_IPIPELINENODEMAPCONTROL_H_

