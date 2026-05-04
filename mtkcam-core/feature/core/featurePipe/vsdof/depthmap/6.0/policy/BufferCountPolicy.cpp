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

#define LOG_TAG "DepthMapPipe/BufferCountPolicy"

#include "6.0/policy/BufferCountPolicy.h"

#include <initializer_list>

#include "6.0/utils/Log.h"
#include "6.0/DepthMapPipeUsage.h"


CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

BufferCountPolicy::BufferCountPolicy(
    const DepthMapPipeUsage& usage)
    : m_pipe_usage(usage),
      m_odt_coefficient(m_pipe_usage.needOdt() ? 3 : 1) {
    CAM_ULOGM_TAGLIFE("BufferCountPolicy::ctor");
#define CONCAT_HW_TIME(setting)                         \
    setSettingsIfExists(setting,                        \
                        ROOT_RUN_MS,                    \
                        FEFM_RUN_MS,                    \
                        N3D_RUN_MS,                     \
                        N3D_LEARNING_RUN_MS,            \
                        WPE_RUN_MS,                     \
                        DVS_RUN_MS,                     \
                        DVP_RUN_MS,                     \
                        ME_RUN_MS,                      \
                        DLDEPTH_RUN_MS,                 \
                        DLDEPTH_RUN_MS,                 \
                        SLANT_RUN_MS,                   \
                        GFAF_RUN_MS,                    \
                        GF_RUN_MS,                      \
                        MAX_PER_FRAME_HW_RUN);

    if (m_pipe_usage.is4K2K()) {
        VSDOF_LOGD("Config 4K HW Runtime");
        CONCAT_HW_TIME(m_settings.SETTING_4K2K);
    } else {
        VSDOF_LOGD("Config FHD HW Runtime");
        CONCAT_HW_TIME(m_settings.SETTING_FHD);
    }
#undef CONCAT_HW_TIME
    printStageHWTime();
    setAllStageBufCount();
    VSDOF_LOGI("ctor, this(%p)", this);
}

BufferCountPolicy::~BufferCountPolicy() {
  CAM_ULOGM_TAGLIFE("BufferCountPolicy::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

bool BufferCountPolicy::setSettingIfExist(const StageTimeMap& subSetting,
                                          DepthMapPipeStage key) {
    if (subSetting.find(key) != subSetting.end()) {
        m_stage_time[key] = subSetting.at(key);
        return true;
    } else {
        m_stage_time[key] = subSetting.at(MAX_PER_FRAME_HW_RUN);
        return false;
    }
}

template <typename... Keys>
void BufferCountPolicy::setSettingsIfExists(const StageTimeMap& subSetting,
                                            Keys... keys) {
    (void)std::initializer_list<int>{(setSettingIfExist(subSetting,
                                                        keys), 0)...};
}

void BufferCountPolicy::printStageHWTime() {
    TRACE_FUNC_ENTER();
    std::ostringstream oss;
    oss << "HW Time {"
        << " ROOT_RUN_MS: " << m_stage_time[ROOT_RUN_MS]
        << " FEFM_RUN_MS: " << m_stage_time[FEFM_RUN_MS]
        << " N3D_RUN_MS: " << m_stage_time[N3D_RUN_MS]
        << " N3D_LEARNING_RUN_MS: " << m_stage_time[N3D_LEARNING_RUN_MS]
        << " WPE_RUN_MS: " << m_stage_time[WPE_RUN_MS]
        << " DVS_RUN_MS: " << m_stage_time[DVS_RUN_MS]
        << " DVP_RUN_MS: " << m_stage_time[DVP_RUN_MS]
        << " ME_RUN_MS: " << m_stage_time[ME_RUN_MS]
        << " DLDEPTH_RUN_MS: " << m_stage_time[DLDEPTH_RUN_MS]
        << " SLANT_RUN_MS: " << m_stage_time[SLANT_RUN_MS]
        << " GFAF_RUN_MS: " << m_stage_time[GFAF_RUN_MS]
        << " GF_RUN_MS: " << m_stage_time[GF_RUN_MS]
        << " MAX_PER_FRAME_HW_RUN: " << m_stage_time[MAX_PER_FRAME_HW_RUN]
        << "}";
    VSDOF_LOGD("%s", oss.str().c_str());
    TRACE_FUNC_EXIT();
}

uint32_t BufferCountPolicy::getStageBufCount(STAGE stageId) {
    if (m_stage_buffer_count.find(stageId) == m_stage_buffer_count.end()) {
        VSDOF_LOGE("No such stage: %d", stageId);
        return m_stage_buffer_count[STAGE::STAGE_TYPE_MAX_HW_RUN];
    }
    return m_stage_buffer_count[stageId];
}

void BufferCountPolicy::setAllStageBufCount() {
#define SET(stageId, funcname) \
    setStageBufCount(stageId, &BufferCountPolicy::funcname); \
    VSDOF_LOGD("%s buffer count: %d", #stageId, m_stage_buffer_count[stageId]);

    SET(STAGE::STAGE_TYPE_ROOT, getROOTBufCount);
    SET(STAGE::STAGE_TYPE_FEFMO, getFEFMOBufCount);
    SET(STAGE::STAGE_TYPE_FEIN, getFEFMOBufCount);
    SET(STAGE::STAGE_TYPE_N3D, getN3DWPEBufCount);
    SET(STAGE::STAGE_TYPE_WPE, getN3DWPEBufCount);
    SET(STAGE::STAGE_TYPE_WPE_LOOP, getN3DWPEBufCount);
    SET(STAGE::STAGE_TYPE_DVS, getDVSBufCount);
    SET(STAGE::STAGE_TYPE_DVS_LOOP, getDVSBufCount);
    SET(STAGE::STAGE_TYPE_DVP, getDVPBufCount);
    SET(STAGE::STAGE_TYPE_DVP_LOOP, getDVPBufCount);
    SET(STAGE::STAGE_TYPE_GF, getGFBufCount);
    SET(STAGE::STAGE_TYPE_GF_TOTAL, getGFBufCount);
    SET(STAGE::STAGE_TYPE_DLDEPTH, getDLDepthBufCount);
    SET(STAGE::STAGE_TYPE_DLDEPTH_LOOP, getDLDepthBufCount);
    SET(STAGE::STAGE_TYPE_ME, getMEBufCount);
    SET(STAGE::STAGE_TYPE_SLANT_NOC, getNOCbufCount);
    SET(STAGE::STAGE_TYPE_SLANT_NOC_LOOP, getNOCbufCount);
    SET(STAGE::STAGE_TYPE_SLANT_DLDEPTH, getDLDepthBufCount);
    SET(STAGE::STAGE_TYPE_SLANT_DLDEPTH_LOOP, getDLDepthBufCount);
    SET(STAGE::STAGE_TYPE_MAX_HW_RUN, getMaxPerFrameHWRun);
    SET(STAGE::STAGE_TYPE_TOTAL_PREVIEW, getTotalPreviewRun);
    SET(STAGE::STAGE_TYPE_TOTAL_RECORD, getTotalRecordRun);
#undef SET
}

void BufferCountPolicy::setStageBufCount(STAGE stageId,
    uint32_t (BufferCountPolicy::*getBufCountFunc)(STAGE) const) {
    m_stage_buffer_count[stageId] = (this->*getBufCountFunc)(stageId);
}

uint32_t BufferCountPolicy::calculateBufCount(STAGE stageId,
                                              const uint32_t BufCount,
                                              bool forceFeFm) const {
    uint32_t StageBufCount = 0;
    auto it = m_stage_buffer_count.find(stageId);
    if (it == m_stage_buffer_count.end()) {
        auto pair = m_settings.ENUMERATE_STAGE_TYPE_MAP.at(stageId);
        uint32_t coefficient = std::get<0>(pair);
        uint32_t offset = std::get<1>(pair);
        StageBufCount = m_odt_coefficient *
                        (coefficient * BufCount + offset);
        StageBufCount = forceFeFm ? 2 * StageBufCount : StageBufCount;
    }
    return StageBufCount;
}

uint32_t BufferCountPolicy::CALC_BUFFER_COUNT(int x) const {
    return ceil(x / (1000.0 / m_pipe_usage.getReqFPS())) + 1;
}

uint32_t BufferCountPolicy::getFEFMOBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(ROOT_RUN_MS) +       \
                                  m_stage_time.at(FEFM_RUN_MS) +       \
                                  m_stage_time.at(N3D_RUN_MS) +        \
                                  m_stage_time.at(N3D_LEARNING_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getROOTBufCount(STAGE stageId) const {
    auto BufCount = m_pipe_usage.isStereoPreview()?
                    CALC_BUFFER_COUNT(m_stage_time.at(N3D_RUN_MS) +     \
                                      m_stage_time.at(WPE_RUN_MS) +     \
                                      m_stage_time.at(DVS_RUN_MS) +     \
                                      m_stage_time.at(SLANT_RUN_MS)):
                    CALC_BUFFER_COUNT(m_stage_time.at(N3D_RUN_MS) +     \
                                      m_stage_time.at(WPE_RUN_MS) +     \
                                      m_stage_time.at(DVS_RUN_MS) +     \
                                      m_stage_time.at(DLDEPTH_RUN_MS) + \
                                      m_stage_time.at(SLANT_RUN_MS));
    BufCount = calculateBufCount(stageId,
                                 BufCount,
                                 m_pipe_usage.isForceFEFMPath());
    return BufCount;
}

uint32_t BufferCountPolicy::getN3DWPEBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(WPE_RUN_MS) + \
                                      m_stage_time.at(DVS_RUN_MS) + \
                                      m_stage_time.at(DVP_RUN_MS));
    BufCount = calculateBufCount(stageId,
                                 BufCount,
                                 m_pipe_usage.isForceFEFMPath());
    return BufCount;
}

uint32_t BufferCountPolicy::getDVSBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(DVS_RUN_MS) +     \
                                      m_stage_time.at(DLDEPTH_RUN_MS) + \
                                      m_stage_time.at(SLANT_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getDVPBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(DVP_RUN_MS) + \
                                      m_stage_time.at(GF_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getSlantBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(DVS_RUN_MS) +     \
                                      m_stage_time.at(DLDEPTH_RUN_MS) + \
                                      m_stage_time.at(SLANT_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getMEBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(ME_RUN_MS) + \
                                      m_stage_time.at(DLDEPTH_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getNOCbufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(DVS_RUN_MS) +     \
                                      m_stage_time.at(DLDEPTH_RUN_MS) + \
                                      m_stage_time.at(SLANT_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getDLDepthBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(DLDEPTH_RUN_MS) + \
                                      m_stage_time.at(SLANT_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getGFBufCount(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(GF_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getMaxPerFrameHWRun(STAGE stageId) const {
    auto BufCount = m_stage_time.at(MAX_PER_FRAME_HW_RUN);
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getTotalPreviewRun(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(ROOT_RUN_MS) +  \
                                      m_stage_time.at(N3D_RUN_MS) +   \
                                      m_stage_time.at(WPE_RUN_MS) +   \
                                      m_stage_time.at(DVS_RUN_MS) +   \
                                      m_stage_time.at(SLANT_RUN_MS) + \
                                      m_stage_time.at(DVP_RUN_MS) +   \
                                      m_stage_time.at(GF_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

uint32_t BufferCountPolicy::getTotalRecordRun(STAGE stageId) const {
    auto BufCount = CALC_BUFFER_COUNT(m_stage_time.at(ROOT_RUN_MS) +   \
                                      m_stage_time.at(N3D_RUN_MS) +    \
                                      m_stage_time.at(WPE_RUN_MS) +    \
                                      m_stage_time.at(DVS_RUN_MS) +    \
                                      m_stage_time.at(ME_RUN_MS) +     \
                                      m_stage_time.at(DLDEPTH_RUN_MS) +\
                                      m_stage_time.at(SLANT_RUN_MS) +  \
                                      m_stage_time.at(GF_RUN_MS));
    BufCount = calculateBufCount(stageId, BufCount);
    return BufCount;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

