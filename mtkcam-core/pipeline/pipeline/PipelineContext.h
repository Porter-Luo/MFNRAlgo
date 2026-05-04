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

#ifndef PIPELINE_PIPELINE_PIPELINECONTEXT_H_
#define PIPELINE_PIPELINE_PIPELINECONTEXT_H_
//
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h>
//
#include <inttypes.h>
#include <stdint.h>
//
#include <memory>
#include <string>
#include <vector>

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {


/******************************************************************************
 *
 ******************************************************************************/
class IPipelineContextManager {
 public:            // Interfaces.
    virtual         ~IPipelineContextManager() = default;

    /**
     * Get the singleton instance of IPipelineContextManager.
     */
    static  auto    get() -> std::shared_ptr<IPipelineContextManager>;

    /**
     * Create an instance of pipeline context.
     *
     * @param[in] name: the name of pipeline context.
     */
    virtual auto    create(const std::string& name)
                      -> std::shared_ptr<IPipelineContext> = 0;
};


/******************************************************************************
 *
 ******************************************************************************/
class PipelineContext
    : public IPipelineContext {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:         // Creation (const and unchanged)
    const std::string                       mName;

 private:           // Configuration
    std::shared_ptr<ISessionLifeHolder>     mpSessionLifeHolder;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:            // Instanciaion
    explicit        PipelineContext(const std::string& name);
    virtual void    onLastStrongRef(const void* id);

 public:            // Attributes
            auto    getName() const -> const std::string& { return mName; }

 public:            // Debugging
            auto    dump() -> void;

 public:            // Request stage
    virtual auto    submitFrame(
                        std::vector<std::shared_ptr<IPipelineFrame>> const& arg,
                        const std::vector<NodeId_T>* rootsOrder)
                      -> int = 0;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineContext Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Configuration
    auto    getSessionLifeHolder() const
              -> std::shared_ptr<ISessionLifeHolder> override;
    auto    setSessionLifeHolder(
                std::shared_ptr<ISessionLifeHolder>const& arg)
              -> void override;

 public:    // Request Stage
    auto    queue(
                std::shared_ptr<IPipelineFrame>const& arg,
                const std::vector<NodeId_T>* rootsOrder = nullptr)
              -> int override;

    auto    queue(
                std::vector<std::shared_ptr<IPipelineFrame>> const& arg,
                const std::vector<NodeId_T>* rootsOrder = nullptr)
              -> int override;
};


/******************************************************************************
*
******************************************************************************/
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
#endif  // PIPELINE_PIPELINE_PIPELINECONTEXT_H_

