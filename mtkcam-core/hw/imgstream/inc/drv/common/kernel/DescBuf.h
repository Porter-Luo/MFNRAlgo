/*
 * Copyright (C) 2022 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_IMGSTREAM_INC_DRV_COMMON_KERNEL_DESCBUF_H_
#define HW_IMGSTREAM_INC_DRV_COMMON_KERNEL_DESCBUF_H_

#include <stdint.h>

#include <memory>
#include <string>
#include <vector>


namespace NSCam {
namespace NSImgStream {


class IHeaderDescBufOps {
 public:
  virtual           ~IHeaderDescBufOps() = default;

  /**
   * @param headerDesc A virtual address of struct header_desc or struct header_desc_norm
   * @param frameNum header_desc::fparams_tnum or header_desc_norm::fparams_tnum
   */
  virtual void      resetBuf(
                        uint64_t headerDesc,
                        size_t frameNum) = 0;

  /**
   * @param headerDesc A virtual address of struct header_desc or struct header_desc_norm
   * @param frameNum header_desc::fparams_tnum or header_desc_norm::fparams_tnum
   */
  virtual void      setFrameNum(uint64_t headerDesc, uint32_t frameNum) = 0;

  /**
   * @param headerDesc A virtual address of struct header_desc or struct header_desc_norm
   * @param frm A zero-based frame index
   * @return struct buf_info*
   */
  virtual void*     getBufInfo(uint64_t headerDesc, uint32_t frm) = 0;
};


class ISinglenodeDescBufOps {
 public:
  virtual           ~ISinglenodeDescBufOps() = default;

  /**
   * @param descbufVa A virtual address of struct singlenode_desc[_norm]
   * @param dma imgsys_video_nodes_id or MTK_IMGSYS_VIDEO_NODE_ID_TUNING_OUT
   * @return A pointer to struct header_desc or struct header_desc_norm
   */
  virtual uint64_t  getHeaderDescOfDma(
                        uint64_t descbufVa,
                        uint32_t dma) = 0;
  /**
   * @param descbufVa A virtual address of struct singlenode_desc[_norm]
   * @return A pointer to struct header_desc or struct header_desc_norm
   */
  virtual uint64_t  getHeaderDescOfTuningMeta(uint64_t descbufVa) = 0;

  /**
   * @param descbufVa A virtual address of struct singlenode_desc[_norm]
   * @return A pointer to struct header_desc or struct header_desc_norm
   */
  virtual uint64_t  getHeaderDescOfCtrlMeta(uint64_t descbufVa) = 0;

  /**
   * @param descbufVa A virtual address of struct singlenode_desc[_norm]
   * @return A pointer to struct header_desc or struct header_desc_norm
   */
  virtual uint64_t  getHeaderDescOfCtrlMetaFromUser(uint64_t descbufVa) = 0;

  /**
   * @param descbufVa A virtual address of struct singlenode_desc[_norm]
   * @return A pointer to the tracking buffer.
   */
  virtual uint64_t* getTrackBuf(uint64_t descbufVa) = 0;

  /**
   * Do the operation: struct singlenode_desc_norm::dmas_enable[dma][frm] = 1
   *
   * @param descbufVa A virtual address of struct singlenode_desc[_norm]
   * @param dma imgsys_video_nodes_id or MTK_IMGSYS_VIDEO_NODE_ID_TUNING_OUT
   * @param frm A zero-based frame index
   */
  virtual void      setDmaEnable(
                        uint64_t descbufVa,
                        uint32_t dma,
                        uint32_t frm) = 0;

  /**
   * @param descbufVa A virtual address of struct singlenode_desc[_norm]
   * @param frameNum header_desc::fparams_tnum or header_desc_norm::fparams_tnum
   */
  virtual void      resetBuf(uint64_t descbufVa, size_t frameNum) = 0;
};


std::shared_ptr<IHeaderDescBufOps>
makeHeaderDescBufOps(uint32_t memMode);

std::shared_ptr<ISinglenodeDescBufOps>
makeSinglenodeDescBufOps(uint32_t memMode);


}   // namespace NSImgStream
}   // namespace NSCam


#endif  // HW_IMGSTREAM_INC_DRV_COMMON_KERNEL_DESCBUF_H_
