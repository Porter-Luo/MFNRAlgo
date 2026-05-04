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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_HALISPIMP_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_HALISPIMP_H_

#include <HalIspImpBase.h>
#include <TuningControlFlow.h>
#include <TopCtrlMgr.h>

#include <memory>
#include <string>  // std::string
#include <vector>  // std::vector
#include <deque>   // std::deque

namespace mtk {
namespace isphal {
namespace v1_0 {

#define PRE_ALLOC_BLOCK_NUM (30)

class HalIspImp : public v1::HalIspImpBase {
 public:  // override
  virtual bool get3AResult(size_t sensor_idx,
                           uint64_t magic_num,
                           int32_t subsample_count,
                           v1_0::IspReadOnlyControl* cam_info_3a,
                           v1_0::IspBlockControl* cam_info,
                           int32_t i4DbCheckLogEn);

  virtual int getCamSysMetaTuning(v1_0::TuningParamP1* tuning_param,
                                  v1_0::ReturnParamP1* p_return);

  virtual int dump4CamSysModule(v1_0::TuningParamP1* tuning_param,
                                  v1_0::ReturnParamP1* p_return);

  virtual int reportStatus4CamSys(v1_0::TuningParamP1* tuning_param,
                                  v1_0::ReturnParamP1* p_return);

  virtual int getImgSysMetaTuning(v1_0::TuningParamDip* tuning_param,
                                  v1_0::ReturnParamDip* p_retrun);

  virtual int sendIspCtrl(kISPCtrl_HalIsp_T eISPCtrl,
                          intptr_t iArg1,
                          uint32_t sizeArg1,
                          intptr_t iArg2,
                          uint32_t sizeArg2);

  virtual bool queryISPBufferInfo(mtk_isp_buf_info* bufferInfo);

  virtual mtk::isphal::Version queryVersion() const {
    return ISPHAL_VERSION_1_0;
  }

  // version info
  virtual int queryMajorVersion() const { return 1; }
  virtual int queryMinorVersion() const { return 0; }
  virtual int queryPatchVersion() const { return 0; }
  virtual std::string queryVersionString() const {
    return std::string("1.0.0");
  }

  virtual bool setFDInfo2Ctrl(IspPerframeControl& rP1CamInfo,
       void* prFaces);

 public:
  explicit HalIspImp(IspInitControl initCtrl);
  ~HalIspImp();

 private:
  int32_t m_i4LogEn;
  int32_t m_i4DbCheckLogEn;
  int32_t m_i4AeRtvEn;
  int32_t m_i4PerframeUpdateToneCurveEn;

  std::mutex m_TrawMtx, m_DipMtx, m_PqDipMtx, m_MeMtx, m_WpeMtx;
  std::shared_ptr<v1::TuningControlFlow> m_tuning_flow_camsys;
  std::shared_ptr<v1::TuningControlFlow> m_tuning_flow_camsys_wpath;
  std::shared_ptr<v1::TuningControlFlow> m_tuning_flow_traw;
  std::shared_ptr<v1::TuningControlFlow> m_tuning_flow_dip;
  std::shared_ptr<v1::TuningControlFlow> m_tuning_flow_pqdip;
  std::shared_ptr<v1::TuningControlFlow> m_tuning_flow_me;
  std::shared_ptr<v1::TuningControlFlow> m_tuning_flow_wpe;
  std::shared_ptr<TopCtrlMgr> m_topctrlmgr;

  // pre-alloc working buffer for IspBlockControl
  typedef struct {
    IspBlockControl* blockControl;
    uint32_t pre_alloc_idx;
  } BlockControlElement;

  IspBlockControl  rP1CamInfo_list[PRE_ALLOC_BLOCK_NUM];
  std::deque<uint32_t> rP1CamInfo_list_index_que;
  std::mutex m_qMutex;

  bool getPreAllocBlockControl(
    uint32_t request_size,
    std::vector<BlockControlElement>& camInfo_list);

  bool releaseBlockControl(
    std::vector<BlockControlElement>& camInfo_list);

  bool setupCamsysBlockControlByResultInfo(
         mtk::isphal::IspTuningBufferP1* tuning_data,
         IspBlockControl* ctrl);

  bool setupImgsysBlockControlByResultInfo(
         mtk::isphal::IspTuningBufferP2* tuning_data,
         IspBlockControl* ctrl);

  bool setupImgsysMetaBufCommonPart(
         const IspBlockControl& ctrl,
         void* reg_out);
  bool setupImgSysBuf4FirmwareALG(
         const IspTuningStatisticsP2* tuning_stat,
         IspBlockControl* ctrl);

  void printCamsysGetResult(v1_0::TuningParamP1* tuning_param,
                            v1_0::ReturnParamP1* p_return);

  void printImgsysGetResult(v1_0::TuningParamDip* tuning_param,
                            v1_0::ReturnParamDip* p_retrun);

  bool setAeRtvHdrIso(IspBlockControl* ctrl);

  void setCamsysReportStatus(
         mtk::isphal::IspTuningBufferP1* tuning_data);

  void summaryReturnVal(IspBlockControl* ctrl);

  void setCamsysVHDRInfo(IspBlockControl* ctrl,
                         mtk_cam_uapi_meta_raw_stats_cfg* buf);

  void setImgsysVHDRInfo(IspBlockControl* ctrl);
};

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_HALISPIMP_H_
