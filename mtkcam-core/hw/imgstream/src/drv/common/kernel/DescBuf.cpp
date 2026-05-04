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

#define LOG_TAG "imgstream-ModuleFunc"

#include <stdint.h>
#include <mtk_header_desc.h>

#include <memory>

#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-swconfigs.h"
#include "kernel/DescBuf.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
/**
 * @param HeaderDescT struct header_desc_norm or struct header_desc
 */
template <typename HeaderDescT>
class CTHeaderDescBufOps : public IHeaderDescBufOps {
 public:
  template <typename U>
  HeaderDescT*      castTo(U va) {
                      return reinterpret_cast<HeaderDescT*>(va);
                    }

  virtual void      resetBuf(uint64_t headerDesc, size_t frameNum) {
    auto hdrDesc = castTo(headerDesc);
    hdrDesc->fparams_tnum = frameNum;
    if (cc_likely(frameNum > 0)) {
      memset(reinterpret_cast<void*>(hdrDesc->fparams),
            0, frameNum * sizeof(struct frameparams));
    }
  }

  virtual void      setFrameNum(uint64_t headerDesc, uint32_t frameNum) {
    castTo(headerDesc)->fparams_tnum = frameNum;
  }

  virtual void*     getBufInfo(uint64_t headerDesc, uint32_t frm) {
    return &(castTo(headerDesc)->fparams[frm][0].bufs[0]);
  }
};


/******************************************************************************
 *
 ******************************************************************************/
/**
 * @param SinglenodeDescT struct singlenode_desc_norm or struct singlenode_desc
 */
template <typename SinglenodeDescT, typename HeaderDescT>
class CTSinglenodeDescBufOps : public ISinglenodeDescBufOps {
 public:
  SinglenodeDescT*  castTo(uint64_t descbufVa) {
                      return reinterpret_cast<SinglenodeDescT*>(descbufVa);
                    }

 public:
  virtual uint64_t  getHeaderDescOfDma(uint64_t descbufVa, uint32_t dma) {
    return reinterpret_cast<uint64_t>(&castTo(descbufVa)->dmas[dma]);
  }

  virtual uint64_t  getHeaderDescOfTuningMeta(uint64_t descbufVa) {
    return reinterpret_cast<uint64_t>(&castTo(descbufVa)->tuning_meta);
  }

  virtual uint64_t  getHeaderDescOfCtrlMeta(uint64_t descbufVa) {
    return reinterpret_cast<uint64_t>(&castTo(descbufVa)->ctrl_meta);
  }

  virtual uint64_t  getHeaderDescOfCtrlMetaFromUser(uint64_t descbufVa) {
    return reinterpret_cast<uint64_t>(&castTo(descbufVa)->ctrl_meta_from_user);
  }

  virtual uint64_t* getTrackBuf(uint64_t descbufVa) {
    return reinterpret_cast<uint64_t*>(&castTo(descbufVa)->req_stat);
  }

  virtual void      setDmaEnable(uint64_t descbufVa,
                        uint32_t dma, uint32_t frm) {
    castTo(descbufVa)->dmas_enable[dma][frm] = 1;
  }

  virtual void      resetBuf(uint64_t descbufVa, size_t frameNum);
};


template <typename SinglenodeDescT, typename HeaderDescT>
void
CTSinglenodeDescBufOps<SinglenodeDescT, HeaderDescT>::
resetBuf(uint64_t descbufVa, size_t frameNum) {
  auto descbuf = castTo(descbufVa);

  descbuf->req_stat = 0;

  memset(descbuf->dmas_enable, 0, sizeof(descbuf->dmas_enable));

  CTHeaderDescBufOps<HeaderDescT> hrDescBufOps;
  hrDescBufOps.resetBuf(reinterpret_cast<uint64_t>(
                        &descbuf->tuning_meta),
                        frameNum);
  hrDescBufOps.resetBuf(reinterpret_cast<uint64_t>(
                        &descbuf->ctrl_meta),
                        frameNum);
  hrDescBufOps.resetBuf(reinterpret_cast<uint64_t>(
                        &descbuf->ctrl_meta_from_user),
                        frameNum);
}


/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IHeaderDescBufOps>
makeHeaderDescBufOps(uint32_t memMode) {
  switch (memMode) {
    case MEMORY_MODE_NORMAL:
      return std::make_shared<CTHeaderDescBufOps<struct header_desc_norm>>();
    case MEMORY_MODE_SMVR:
      return std::make_shared<CTHeaderDescBufOps<struct header_desc>>();
    default:
      break;
  }
  MY_LOGW("Unsupported memMode=%u", memMode);
  return nullptr;
}


std::shared_ptr<ISinglenodeDescBufOps>
makeSinglenodeDescBufOps(uint32_t memMode) {
  switch (memMode) {
    case MEMORY_MODE_NORMAL:
      return std::make_shared<CTSinglenodeDescBufOps
                    <struct singlenode_desc_norm, struct header_desc_norm>>();
    case MEMORY_MODE_SMVR:
      return std::make_shared<CTSinglenodeDescBufOps
                    <struct singlenode_desc, struct header_desc>>();
    default:
      break;
  }
  MY_LOGW("Unsupported memMode=%u", memMode);
  return nullptr;
}


}   // namespace NSImgStream
}   // namespace NSCam

