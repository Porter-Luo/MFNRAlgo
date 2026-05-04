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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_POLICY_BUFFERCOUNTPOLICY_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_POLICY_BUFFERCOUNTPOLICY_H_

#include <math.h>
#include <tuple>

#include <memory>
#include <unordered_map>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

enum DepthMapPipeStage {
    ROOT_RUN_MS,
    FEFM_RUN_MS,
    N3D_RUN_MS,
    N3D_LEARNING_RUN_MS,
    WPE_RUN_MS,
    DVS_RUN_MS,
    DVP_RUN_MS,
    ME_RUN_MS,
    DLDEPTH_RUN_MS,
    SLANT_RUN_MS,
    GFAF_RUN_MS,
    GF_RUN_MS,
    MAX_PER_FRAME_HW_RUN
};

using StageTimeMap = std::unordered_map<DepthMapPipeStage, uint32_t>;
// <coefficient, offset>
using ParamTuple = std::tuple<uint32_t, uint32_t>;

const struct StageExecutionTime {
 public:
    StageTimeMap SETTING_4K2K {
        {ROOT_RUN_MS,                   3},
        {FEFM_RUN_MS,                   16},
        {N3D_RUN_MS,                    10},
        {N3D_LEARNING_RUN_MS,           8},
        {WPE_RUN_MS,                    10},
        {DVS_RUN_MS,                    14},
        {DVP_RUN_MS,                    14},
        {ME_RUN_MS,                     20},
        {DLDEPTH_RUN_MS,                30},
        {SLANT_RUN_MS,                  10},
        {GFAF_RUN_MS,                   16},
        {GF_RUN_MS,                     5},
        {MAX_PER_FRAME_HW_RUN,          17}
    };
    StageTimeMap SETTING_FHD {
        {ROOT_RUN_MS,                   3},
        {FEFM_RUN_MS,                   8},
        {N3D_RUN_MS,                    8},
        {N3D_LEARNING_RUN_MS,           8},
        {WPE_RUN_MS,                    8},
        {DVS_RUN_MS,                    5},
        {DVP_RUN_MS,                    20},
        {ME_RUN_MS,                     20},
        {DLDEPTH_RUN_MS,                20},
        {SLANT_RUN_MS,                  8},
        {GFAF_RUN_MS,                   8},
        {GF_RUN_MS,                     8},
        {MAX_PER_FRAME_HW_RUN,          17}
    };
    enum eEnumeratorStageType {
        STAGE_TYPE_ROOT = 0,
        STAGE_TYPE_FEFMO,
        STAGE_TYPE_FEIN,
        STAGE_TYPE_N3D,
        STAGE_TYPE_WPE,
        STAGE_TYPE_WPE_LOOP,
        STAGE_TYPE_DVS,
        STAGE_TYPE_DVS_LOOP,
        STAGE_TYPE_DVP,
        STAGE_TYPE_DVP_LOOP,
        STAGE_TYPE_GF,
        STAGE_TYPE_GF_TOTAL,
        STAGE_TYPE_DLDEPTH,
        STAGE_TYPE_DLDEPTH_LOOP,
        STAGE_TYPE_ME,
        STAGE_TYPE_SLANT_NOC,
        STAGE_TYPE_SLANT_NOC_LOOP,
        STAGE_TYPE_SLANT_DLDEPTH,
        STAGE_TYPE_SLANT_DLDEPTH_LOOP,
        STAGE_TYPE_MAX_HW_RUN,
        STAGE_TYPE_TOTAL_PREVIEW,
        STAGE_TYPE_TOTAL_RECORD
    };
    std::unordered_map<eEnumeratorStageType, ParamTuple>
        ENUMERATE_STAGE_TYPE_MAP {
        {STAGE_TYPE_ROOT,                              {1, 0}},
        {STAGE_TYPE_FEFMO,                             {2, 0}},
        {STAGE_TYPE_FEIN,                              {1, 0}},
        {STAGE_TYPE_N3D,                               {1, 2}},
        {STAGE_TYPE_WPE,                               {1, 0}},
        {STAGE_TYPE_WPE_LOOP,                          {1, 1}},
        {STAGE_TYPE_DVS,                               {1, 0}},
        {STAGE_TYPE_DVS_LOOP,                          {1, 1}},
        {STAGE_TYPE_DVP,                               {1, 0}},
        {STAGE_TYPE_DVP_LOOP,                          {1, 1}},
        {STAGE_TYPE_GF,                                {1, 0}},
        {STAGE_TYPE_GF_TOTAL,                          {3, 1}},
        {STAGE_TYPE_DLDEPTH,                           {1, 0}},
        {STAGE_TYPE_DLDEPTH_LOOP,                      {1, 1}},
        {STAGE_TYPE_ME,                                {1, 0}},
        {STAGE_TYPE_SLANT_NOC,                         {1, 0}},
        {STAGE_TYPE_SLANT_NOC_LOOP,                    {1, 1}},
        {STAGE_TYPE_SLANT_DLDEPTH,                     {1, 0}},
        {STAGE_TYPE_SLANT_DLDEPTH_LOOP,                {1, 1}},
        {STAGE_TYPE_MAX_HW_RUN,                        {1, 0}},
        {STAGE_TYPE_TOTAL_PREVIEW,                     {1, 0}},
        {STAGE_TYPE_TOTAL_RECORD,                      {1, 0}},
    };
};

class DepthMapPipeUsage;

class BufferCountPolicy
    :public std::enable_shared_from_this<BufferCountPolicy> {
 public:
    explicit BufferCountPolicy(const DepthMapPipeUsage& usage);
    ~BufferCountPolicy();

    using STAGE = StageExecutionTime::eEnumeratorStageType;

    uint32_t getStageBufCount(STAGE stageId);
    std::shared_ptr<BufferCountPolicy> getPtr() {
        return shared_from_this();
    }
 private:
    uint32_t CALC_BUFFER_COUNT(int x) const;
    uint32_t getFEFMOBufCount(STAGE stageId) const;
    uint32_t getROOTBufCount(STAGE stageId) const;
    uint32_t getN3DWPEBufCount(STAGE stageId) const;
    uint32_t getDVSBufCount(STAGE stageId) const;
    uint32_t getSlantBufCount(STAGE stageId) const;
    uint32_t getDVPBufCount(STAGE stageId) const;
    uint32_t getMEBufCount(STAGE stageId) const;
    uint32_t getNOCbufCount(STAGE stageId) const;
    uint32_t getDLDepthBufCount(STAGE stageId) const;
    uint32_t getGFBufCount(STAGE stageId) const;
    uint32_t getMaxPerFrameHWRun(STAGE stageId) const;
    uint32_t getTotalPreviewRun(STAGE stageId) const;
    uint32_t getTotalRecordRun(STAGE stageId) const;
    bool setSettingIfExist(const StageTimeMap& subSetting,
                           DepthMapPipeStage key);
    template <typename... Keys>
    void setSettingsIfExists(const StageTimeMap& subSetting,
                             Keys... keys);
    void printStageHWTime();
    uint32_t calculateBufCount(STAGE stageId,
                           uint32_t time,
                           bool forceFeFm = false) const;
    void setAllStageBufCount();
    void setStageBufCount(STAGE stageId,
            uint32_t (BufferCountPolicy::*getBufCountFunc)(STAGE) const);
    StageTimeMap m_stage_time;
    StageExecutionTime m_settings;
    const DepthMapPipeUsage& m_pipe_usage;
    const int m_odt_coefficient;
    std::unordered_map<STAGE, uint32_t> m_stage_buffer_count;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_POLICY_BUFFERCOUNTPOLICY_H_
