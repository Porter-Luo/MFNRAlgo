/********************************************************************************************
 *     Copyright [2020] <MediaTek>
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_SWTOPCTRLMGR_ISP_7_SWTOPCTRLMGR_H_

#define AAA_SWTOPCTRLMGR_ISP_7_SWTOPCTRLMGR_H_

#include <camera_custom_isp_nvram.h>
#include <tuning_mapping/cam_idx_struct_sw_top_ctrl.h>
#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning/ver1/isp_tuning_custom.h>
#include <pthread.h>
#include <deque>
#include <list>
#include <mutex>
#include <string>
#include <vector>
#include <unordered_map>
#include <map>
#include <bitset>  // std::bitset
#include <utility>

namespace NSIspTuning {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Top Control Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class SwTopCtrlMgr {
 public:
  static SwTopCtrlMgr* getInstance(uint32_t const sensor_idx);

 private:
  uint32_t m_sensor_idx;
  bool m_debugEnable;
  std::vector<std::vector<int>> top_ctrl_data[F_SW_TOP_DB_MODULE_NUM];
  std::deque<std::pair<sw_top_control_dimension, int>>
    mapping_raw_data[F_SW_TOP_DB_MODULE_NUM];
  std::unordered_map<uint64_t, int> QRY2Result[F_SW_TOP_DB_MODULE_NUM];
  std::mutex m_lock;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  MsyuvMgr
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  explicit SwTopCtrlMgr(uint32_t const sensor_idx);
  virtual ~SwTopCtrlMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void getCtrl(void* p_out,
  int data_size, SW_TOP_DB_MODULE module,
               const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& input);
  bool init();

 private:
  int searchReplaceKey(sw_top_control_dimension& input,
                       SW_TOP_DB_MODULE module);
};

};  // namespace NSIspTuning

#endif  // AAA_SWTOPCTRLMGR_ISP_7_SWTOPCTRLMGR_H_
