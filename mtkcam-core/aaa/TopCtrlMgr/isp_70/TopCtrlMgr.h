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
#ifndef AAA_TOPCTRLMGR_ISP_70_TOPCTRLMGR_H_

#define AAA_TOPCTRLMGR_ISP_70_TOPCTRLMGR_H_

#include <aaa/TopCtrlMgr/isp_70/TopCtrlProvider.h>
#include <tuning_mapping/cam_idx_struct_top_ctrl.h>
#include <tuning_mapping/cam_idx_struct_top_dim.h>
#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning/ver1/isp_tuning_custom.h>
#include <mtkcam-core/utils/LRUCache/LRUCache.h>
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
#include <memory>

#define TOP_LRU_CACHE_BUFFER_SIZE (2000)

namespace NSIspTuning {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Top Control Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class TopCtrlMgr {
 public:
  static std::shared_ptr<TopCtrlMgr> getInstance(
     uint32_t const sensor_idx, uint64_t user_id);

 private:
  struct my_hash {
    std::size_t operator()(const top_control_dimension& sqry) const {
      return sqry.to_hash();
    }
  };

 private:
  uint32_t m_sensor_idx;
  uint64_t m_user_id;
  bool m_debugEnable;
  LRU_CACHE<top_control_dimension, int, my_hash> QRY2Result;
  std::mutex m_lock;
  std::shared_ptr<TopCtrlDataProvider> top_control_dataprovider;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  MsyuvMgr
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  explicit TopCtrlMgr(uint32_t const sensor_idx, uint64_t user_id);
  virtual ~TopCtrlMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  int getIndex(CAM_IDX_QRY_COMB_ISP7* input);
  int getDataId(int row);
  void* getControl();
  bool init();

 private:
  int searchReplaceKey(top_control_dimension& input);
};

};  // namespace NSIspTuning

#endif  // AAA_TOPCTRLMGR_ISP_70_TOPCTRLMGR_H_
