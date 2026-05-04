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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNINGCONTROLFLOW_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNINGCONTROLFLOW_H_
#include <isphal/utils/Size.h>  // Size

#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer
#include <IspBlock.h>
#include <ispblocks/IspBlockControls.h>
#include <tuning/TuningDataProvider.h>
#include <TopCtrlMgr.h>
#include <module_control.h>

#include <isphal/TuningParam.h>

#include <array>       // std::array
#include <cstdint>     // uint32_t
#include <functional>  // std::function
#include <memory>
#include <tuple>       // std::tuple
#include <vector>      // std::vector
#include <utility>
#include <string>
#include <unordered_map>

namespace NSIspTuning {
// forward declare for mgrs
class CcmMgr;
class GmaMgr;
class GgmMgr;
class TnrMgr;
class MeMgr;
class MmMgr;
class TncMgr;
class FusMgr;
class MsyuvMgr;
class HlrMgr;
class IspLscMgr;
class IspLtmMgr;
class IspMeTcyMgr;
class RnrMgr;
class AiColorMgr;
class FaceMgr;
class CacMgr;
class IcGyroMgr;
class DynObcMgr;
}  // namespace NSIspTuning

namespace mtk {
namespace isphal {

namespace v1_0 {
    enum IspPipe {
        kIspPipe_Pass1,
        kIspPipe_Pass2,
        kIspPipe_Traw,
        kIspPipe_Dip,
        kIspPipe_PqDip,
        kIspPipe_Me,
        kIspPipe_Wpe,
        kIspPipe_Pass1WPath,
        kIspPipe_Dpe
    };
};  // namespace v1_0

namespace v1 {

enum BatchType{
  kBatchUnSupport = 0,
  kBatchSwSupport,
  kBatchAlgSupport
};

enum TupleIdxPipeElement {
  kTupleIdxElement = 0,
  kTupleIdxName,
  kTupleIdxBatchType,
};

typedef std::tuple<std::shared_ptr<mtk::isphal::v1::IspBlock>,
  std::string, BatchType>
    PipeElement;

/**
 * Control flow of tuning. Manage the ISP block pipelines.
 * Caller must invoke createTuningControlFlow to create the specified
 * tuning control flow.
 */
class TuningControlFlow {
 public:
    static std::shared_ptr<v1::TuningControlFlow> createInstance(
        mtk::isphal::v1_0::IspInitControl initCtrl,
        v1_0::IspPipe pipe);

    static uint32_t getTotalModuleCount();

    static int32_t prepareTopControl(
        size_t sensor_idx,
        size_t sensor_dev,
        uint64_t user_id,
        v1_0::IspPipe pipe,
        mtk::isphal::v1_0::IspBlockControl* ctrl,
        TopCtrlMgr* topctrlmgr);

    /**
     * Per-frame validation, to update db key by per-frame control info.
     *  @param[in/out] ctrl     Per-frame control.
     *  @return 0 indicates to ok, otherwise checks error code.
     */
    static int updateDBKey(
        mtk::isphal::v1_0::IspBlockControl* ctrl,
        std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> tuning_provider);
    static int updateDBKeyBy3AStatistics(
        mtk::isphal::v1_0::IspBlockControl* ctrl,
        std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> tuning_provider);

    /**
     * Recognize if is W path on rgbw mode.
     *  @param[in] ctrl     Per-frame control.
     *  @return true if yes, otherwise return false.
     */
    static bool rgbw_w_path(mtk::isphal::v1_0::IspBlockControl* ctrl);

    explicit TuningControlFlow(
        mtk::isphal::v1_0::IspInitControl initCtrl,
        v1_0::IspPipe pipe);
    virtual ~TuningControlFlow();

 public:
    /**
     * Config ISP blocks.
     */
    virtual int config(const mtk::isphal::v1_0::IspBlockConfig& cfg);

    virtual int getSubModuleNumList(std::vector<uint32_t> &list);

    /**
     * Per-frame validation, to generate the ISP register settings.
     *  @param[in] ctrl         Per-frame control.
     *  @param[in/out] tbuf     The given tuning buffer stored with data from
     *                          NVRAM.
     *  @return 0 indicates to ok, otherwise checks error code.
     */
    virtual int perframe(mtk::isphal::TuningBuffer* tbuf,
            mtk::isphal::v1_0::IspBlockControl* ctrl);

    /**
     * Per-frame validation, to generate the ISP register settings.
     *  @param[in] ctrl         Per-frame control.
     *  @param[in/out] tbuf     The given tuning buffer stored with data from
     *                          NVRAM.
     *  @return 0 indicates to ok, otherwise checks error code.
     */
    virtual int batchframe(std::vector<mtk::isphal::TuningBuffer>& tbuf_list,
            std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list);

    /**
     * Per-frame validation, to generate the ISP register settings.
     *  @param[in] ctrl         Per-frame control.
     *  @param[in/out] tbuf     The given tuning buffer stored with data from
     *                          NVRAM.
     *  @return 0 indicates to ok, otherwise checks error code.
     */
    virtual int dumpPipeNDD(mtk::isphal::TuningBuffer* tbuf,
            mtk::isphal::v1_0::IspBlockControl* ctrl);

    /**
     * Receive ISP controls from Mediatek middleware and do corresponding handle
     *  @param [in] eISPCtrl: control code
     *  @param [in] iArg1: input1
     *  @param [in] iArg2: input2
     *  @return 0 for ok, otherwise checks POSIX error code. Basically, if the
     *   control is not support, returns -ENOTSUP.
     */
    virtual int sendIspCtrl(v1_0::kISPCtrl_HalIsp_T eISPCtrl,
                          intptr_t iArg1,
                          uint32_t sizeArg1,
                          intptr_t iArg2,
                          uint32_t sizeArg2);

    /**
     * Parse top control from MTK_ISP_MODULES_CONTROL for specific module
     *  @param [in] rCamInfo: per-frame control
     *  @param [in] feature: module enum
     *  @return enable/disable bit for specific module.
     */
    static bool getDisableCtrl(
      mtk::isphal::v1_0::IspBlockControl& rCamInfo,
      eISP_MOUDLE_CONTORL feature);

 public:  // v1.0 methods
    /**
     */
    virtual int setEnableMask();

 private:
    uint32_t m_verify_mode;

    bool createDynamicMgrs();

 protected:
    size_t m_sensor_index;
    size_t m_sensor_dev;  // sensor device id
    uint64_t m_user_id;
    v1_0::IspPipe m_pipe;
    NSIspTuning::IDXCACHE_STAGE m_stage;
    std::vector<PipeElement> m_ispblocks;
    std::unordered_map<std::string,
        std::shared_ptr<mtk::isphal::v1::IspBlock> > m_map_ispblocks;
    std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> m_tuning_provider;
    std::shared_ptr<NSIspTuning::IspTuningCustom> m_ispTuningCustom;
    ITuningCacheMgr* m_tuning_cache_mgr;

    // keep mgr's life
    struct INST_DYNAMIC_MGR_T {
      std::shared_ptr<NSIspTuning::CcmMgr>      instance_ccm;
      std::shared_ptr<NSIspTuning::GmaMgr>      instance_gma;
      std::shared_ptr<NSIspTuning::GgmMgr>      instance_ggm;
      std::shared_ptr<NSIspTuning::TnrMgr>      instance_tnr;
      std::shared_ptr<NSIspTuning::MeMgr>       instance_me;
      std::shared_ptr<NSIspTuning::MmMgr>       instance_mm;
      std::shared_ptr<NSIspTuning::TncMgr>      instance_tnc;
      std::shared_ptr<NSIspTuning::FusMgr>      instance_fus;
      std::shared_ptr<NSIspTuning::MsyuvMgr>    instance_msyuv;
      std::shared_ptr<NSIspTuning::HlrMgr>      instance_hlr;
      std::shared_ptr<NSIspTuning::IspLscMgr>   instance_lsc;
      std::shared_ptr<NSIspTuning::IspLtmMgr>   instance_ltm;
      std::shared_ptr<NSIspTuning::IspMeTcyMgr> instance_metcy;
      std::shared_ptr<NSIspTuning::RnrMgr>      instance_rnr;
      std::shared_ptr<NSIspTuning::AiColorMgr>  instance_aicolor;
      std::shared_ptr<NSIspTuning::FaceMgr>     instance_face;
      std::shared_ptr<NSIspTuning::CacMgr>      instance_cac;
      std::shared_ptr<NSIspTuning::IcGyroMgr>   instance_icgyro;
      std::shared_ptr<NSIspTuning::DynObcMgr>   instance_dynobc;
    } m_mgrs_holder;

    std::mutex m_holder_lock;
};

};  // namespace v1
};  // namespace isphal
};  // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNINGCONTROLFLOW_H_

