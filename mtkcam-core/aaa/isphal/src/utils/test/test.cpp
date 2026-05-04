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

// public headers
#include <mtkcam-interfaces/isphal/Buffer.h>
#include <isphal/utils/ImageBuffer.h>
#include <isphal/utils/ImageFormats.h>
#include <mtkcam-interfaces/isphal/Predefines.h>
#include <isphal/utils/PropertyStrings.h>
#include <isphal/utils/Size.h>
#include <isphal/utils/VersionInfo.h>

// private headers
#include <isphalimp/utils/BaseObject.h>
#define LOG_TAG "test"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>
#include <isphalimp/utils/TuningBuffer.h>
#include <regs/cam_reg.h>
#include <regs/dip_reg.h>

// stl
#include <array>  // std::array
#include <cstddef>  // offsetof
#include <cstdint>  // uint64_t
#include <cstdio>
#include <cstdlib>  // std::rand
#include <cstring>  // ::memcmp
#include <ctime>  // std::time
#include <iostream>
#include <memory>
#include <string>  // std::string
#include <typeinfo>  // std::type_info
#include <utility>


#define LOGD HAL_LLD1
#define LOGE HAL_LLE1
inline void newline() { LOGD(""); }

// using namespace std;

int test_BaseObject();
int test_Buffer();
int test_ImageBuffer();
int test_Properties();
int test_StatisticBuffer();
int test_TuningBuffer();
int test_TuningBuffer_registerTable();

/* main program */
int main(int argc, char **argv) {
    std::srand(std::time(nullptr));  // update random seed

    int result = 0;
    LOGD("[  Test BaseObject  ]");
    result |= test_BaseObject();
    newline();

    LOGD("[  Test Buffer  ]");
    result |= test_Buffer();
    newline();

    LOGD("[  Test Properties  ]");
    result |= test_Properties();
    newline();

    LOGD("[  Test TuningBuffer  ]");
    result |= test_TuningBuffer();
    newline();

    LOGD("[  Test TuningBuffer of dip_a_reg_t  ]");
    result |= test_TuningBuffer_registerTable();
    newline();

    // ------------------------------------------------------------------------
    // Result
    // ------------------------------------------------------------------------
    if (result == 0) {
        cout << "[PASS]" << endl;
    } else {
        cout << "[FAILED]" << endl;
    }
    cout << endl;

    return 0;
}


int test_BaseObject() {
    int result = 0;
    {  // test IDs are unique or not
        std::array<mtk::isphal::BaseObject*, 10> objects;
        uint64_t id = 0;
        bool test_ok = true;
        for (auto& obj : objects) {
            obj = new mtk::isphal::BaseObject();
            if (id == static_cast<uint64_t>(obj->getId()))
                test_ok &= false;  // mark failed
        }

        if (test_ok) {
            LOGD("test unique id --> [OK]");
        } else {
            LOGE("test unique id --> [FAILED]");
            result |= -1;
        }

        for (auto&& itr : objects) delete itr;
    }
    {  // test copy, move oeprator
        mtk::isphal::BaseObject obj1;
        mtk::isphal::BaseObject obj2;
        obj1 = std::move(obj2);
        // unique ID should always be different
        if (obj1.getId() != obj2.getId()) {
            LOGD("test move operator --> [OK]");
        } else {
            LOGE("test move operator --> [FAILED]");
            result |= -1;
        }
    }

    return result;
}


int test_Buffer() {
    constexpr int VA = 0xDEADBEEF;
    constexpr int PA = 0xBADC0DE0;
    constexpr int FD = 10011;
    constexpr size_t DATASIZE = 1024;
    constexpr size_t BUFFERSIZE = 2048;
    constexpr size_t WRONG_BUFFERSIZE = 1000;

    int result = 0;

    {  // test constructor
        mtk::isphal::Buffer buf0(VA, PA, FD, DATASIZE, BUFFERSIZE);
        const bool test_ok = (buf0.getVa() == VA)
            && (buf0.getPa() == PA)
            && (buf0.getFd() == FD)
            && (buf0.getBufferSize() == BUFFERSIZE)
            && (buf0.getDataSize() == DATASIZE);
        if (test_ok) {
            LOGD("test construct Buffer (w/ default data size) --> [OK]");
        } else {
            LOGE("test construct Buffer (w/ default data size) --> [FAILED]");
            result |= -1;
        }
    }
    {  // test operator ==
        mtk::isphal::Buffer buf0(VA, PA, FD, DATASIZE, BUFFERSIZE);
        mtk::isphal::Buffer buf1(VA, PA, FD, DATASIZE, BUFFERSIZE + 100);
        if (buf0 != buf1) {
            LOGD("test operator == --> [OK]");
        } else {
            LOGE("test operator == --> [FAILED]");
            result |= -1;
        }
    }
    {  // test copy, move operators
        mtk::isphal::Buffer buf0(VA, PA, FD, DATASIZE, BUFFERSIZE);
        mtk::isphal::Buffer buf1;
        buf1 = buf0;
        if (buf0 == buf1) {
            LOGD("test copy operator --> [OK]");
        } else {
            LOGE("test copy operator --> [FAILED]");
            result |= -1;
        }

        mtk::isphal::Buffer buf2(std::move(buf0));
        if (buf1 == buf2) {
            LOGD("test move operator --> [OK]");
        } else {
            LOGE("test move operator --> [FAILED]");
            result |= -1;
        }
    }
    {  // invalid info test
        mtk::isphal::Buffer buf0(0, 0, 0, DATASIZE, BUFFERSIZE);
        mtk::isphal::Buffer buf1(0, 0, 0, DATASIZE, WRONG_BUFFERSIZE);
        if (!buf0 && !buf1) {
            LOGD("test invalid info error handling --> [OK]");
        } else {
            LOGE("test invalid info error handling --> [FAILED]");
            result |= -1;
        }
    }
    {  // test reset
        mtk::isphal::Buffer buf0(VA, PA, FD, DATASIZE, BUFFERSIZE);
        bool test_ok = true;
        buf0.reset();  // clear to an empty Buffer
        test_ok = test_ok && !buf0;

        const mtk::isphal::Buffer buf1(VA, PA, FD, DATASIZE, BUFFERSIZE);
        buf0.reset(&buf1);
        test_ok = test_ok && (buf0 == buf1);

        if (test_ok) {
            LOGD("test Buffer::reset --> [OK]");
        } else {
            LOGE("test Buffer::reset --> [FAILED]");
            result |= -1;
        }
    }

    return result;
}


int test_ImageBuffer() {
    constexpr int VA[3] = { 10011, 10012, 10013 };
    constexpr int PA[3] = { 0xBBB, 0xCCC, 0xDDD };
    constexpr int FD[3] = { 20005, 20006, 20007 };
    constexpr size_t WIDTH = 1920;
    constexpr size_t HEIGHT = 1080;
    constexpr size_t PLANECOUNT = 3;
    constexpr std::array<size_t, 3> BPP = { 2, 1, 1 };
    constexpr std::array<size_t, 3> STRIDES = {
        (WIDTH + 4) * BPP[0],
        (WIDTH + 4) * BPP[1],
        (WIDTH + 4) * BPP[2]};
    constexpr std::array<size_t, 3> SCANLINES = {
        HEIGHT + 2, HEIGHT + 2, HEIGHT +2 };
    constexpr std::array<size_t, 3> DATASIZES = {
        STRIDES[0] * BPP[0],
        STRIDES[1] * BPP[1],
        STRIDES[2] * BPP[2]};

    constexpr std::array<size_t, 3> BUFFERSIZES = {
        DATASIZES[0] + 100, DATASIZES[1] + 50, DATASIZES[2] + 50 };

    using mtk::isphal::Buffer;
    using Buffers = mtk::isphal::ImageBuffer::Buffers;
    const Buffers BUFFERS {
            Buffer(VA[0], PA[0], FD[0], DATASIZES[0], BUFFERSIZES[0]),
            Buffer(VA[1], PA[1], FD[1], DATASIZES[1], BUFFERSIZES[1]),
            Buffer(VA[2], PA[2], FD[2], DATASIZES[2], BUFFERSIZES[2])};

    int result = 0;

    {  // valid information
        ImageBuffer imgbuf(WIDTH, HEIGHT, PLANECOUNT, STRIDES, SCANLINES,
                BPP, BUFFERS);
        bool test_ok = imgbuf.getWidth() == WIDTH
            && imgbuf.getHeight() == HEIGHT
            && imgbuf.getPlaneCount() == PLANECOUNT;
        for (size_t i = 0; i < PLANECOUNT; ++i) {
            test_ok &= imgbuf.getVa(i) == VA[i]  // va
                && imgbuf.getPa(i) == PA[i]  // pa
                && imgbuf.getFd(i) == FD[i]  // fd
                && imgbuf.getStride(i) == STRIDES[i]
                && imgbuf.getScanlines(i) == SCANLINES[i]
                && imgbuf.getBytesPerPixel(i) == BPP[i]
                && imgbuf.getDataSize(i) == DATASIZES[i]
                && imgbuf.getBufferSize(i) == BUFFERSIZES[i];

            if (!test_ok) break;
        }
        if (test_ok) {
            LOGD("test ImageBuffer info retrieve --> [OK]");
        } else {
            LOGE("test ImageBuffer info retrieve --> [FAILED]");
            result |= -1;
        }
    }
    {  // construct 1-D ImageBuffer
        mtk::isphal::Buffer buf(VA[0], PA[0], FD[0],
                DATASIZES[0], BUFFERSIZES[0]);

        ImageBuffer imgbuf(WIDTH, HEIGHT, buf);
        const bool test_ok = imgbuf.getWidth() == WIDTH
            && imgbuf.getHeight() == HEIGHT
            && imgbuf.getStride(0) == WIDTH  // assume bpp is 1
            && imgbuf.getScanlines(0) == HEIGHT  // assume bpp is 1
            && imgbuf.getVa(0) == VA[0]
            && imgbuf.getPa(0) == PA[0]
            && imgbuf.getFd(0) == FD[0]
            && imgbuf.getDataSize(0) == DATASIZES[0]
            && imgbuf.getBufferSize(0) == BUFFERSIZES[0]
            && imgbuf.getBytesPerPixel(0) == 1;

        if (test_ok) {
            LOGD("test 1-D ImageBuffer --> [OK]");
        } else {
            LOGE("test 1-D ImageBuffer --> [FAILED]");
            result |= -1;
        }
    }
    {  // an invalid ImageBuffer
        auto buffers = BUFFERS;
        buffers[2].reset();
        ImageBuffer imgbuf(WIDTH, HEIGHT, PLANECOUNT, STRIDES, SCANLINES,
                BPP, buffers);
        if (!imgbuf) {
            LOGD("test invalid ImageBuffer --> [OK]");
        } else {
            LOGE("test invalid ImageBuffer --> [FAILED]");
            result |= -1;
        }
    }

    {  // an invalid ImageBuffer (stride < width)
        ImageBuffer imgbuf(WIDTH, HEIGHT, PLANECOUNT, {0, 0, 0}, SCANLINES,
                BPP, BUFFERS);
        if (!imgbuf) {
            LOGD("test invalid ImageBuffer --> [OK]");
        } else {
            LOGE("test invalid ImageBuffer --> [FAILED]");
            result |= -1;
        }
    }

    {  // test operator ==, !=
      ImageBuffer imgbuf1(WIDTH, HEIGHT, PLANECOUNT, STRIDES, SCANLINES,
              BPP, BUFFERS);
      ImageBuffer imgbuf2(WIDTH, HEIGHT, PLANECOUNT, STRIDES, SCANLINES,
              BPP, BUFFERS);
      ImageBuffer imgbuf3(WIDTH - 2, HEIGHT - 2, PLANECOUNT, STRIDES, SCANLINES,
              BPP, BUFFERS);
      if ((imgbuf1 == imgbuf2) && (imgbuf1 != imgbuf3)) {
          LOGD("test ImageBuffer::operator==,!= --> [OK]");
      } else {
          LOGE("test ImageBuffer::operator==,!= --> [FAILED]");
          result |= -1;
      }
    }

    return result;
}


int test_Properties() {
    constexpr const char* PROPERTY_P1_NAME = "test.property.p1";
    constexpr int PROPERTY_P1_VAL = 1024;

    int result = 0;

    {  // test property_get, the value should be the default value.
        char value[256] = {};
        std::string property_string = std::to_string(PROPERTY_P1_VAL);

        auto r = mtk::isphal::property_get(
            PROPERTY_P1_NAME, value, property_string.c_str());

        if (r != 0 || std::string(value) != property_string) {
            LOGE("test property_get --> [FAILED]");
            result |= -1;
        } else {
            LOGD("test property_get --> [OK]");
        }
    }

    {  // test property_get_int32,
        auto value = mtk::isphal::GET_PROP(
                PROPERTY_P1_NAME, PROPERTY_P1_VAL);
        if (value == PROPERTY_P1_VAL) {
            LOGD("test property_get_int32 --> [OK]");
        } else {
            LOGE("test property_get_int32 --> [FAILED]");
            result |= -1;
        }
    }

    return result;
}

int test_TuningBuffer() {
    // helper to generate a random value
    auto gen_random_value = []() -> uint32_t {
        return static_cast<uint32_t>(std::rand());
    };

    constexpr size_t REG_CNT = 10;
    constexpr size_t REG_DATA_SIZE = REG_CNT * sizeof(uint32_t);
    const uint32_t REG_DATA[REG_CNT] = {
        gen_random_value(), gen_random_value(),
        gen_random_value(), gen_random_value(),
        gen_random_value(), gen_random_value(),
        gen_random_value(), gen_random_value(),
        gen_random_value(), gen_random_value()};

    constexpr size_t BIG_REG_CNT = 2000;
    std::unique_ptr<uint32_t[]> reg_data = std::unique_ptr<uint32_t[]>(
            new uint32_t[BIG_REG_CNT], std::default_delete<uint32_t[]>());

    int result = 0;

    {  // test empty TuningBuffer
        TuningBuffer b;
        if (!b && b.isEmpty()) {
            LOGD("test operator bool, isEmpty --> [OK]");
        } else {
            LOGE("test operator bool, isEmpty --> [FAILED]");
            result |= -1;
        }
    }
    {  // test internal storage, set, get, dirty mechanism
        TuningBuffer b(REG_CNT);
        for (size_t i = 0; i < REG_CNT; ++i) {
            b.set(i, REG_DATA[i]);
        }
        int r = ::memcmp(b.getData(), REG_DATA, REG_DATA_SIZE);
        if (r == 0) {
            LOGD("test internal storage, TuningBuffer::set --> [OK]");
        } else {
            LOGE("test internal storage, TuningBuffer::set --> [FAILED]");
            result |= -1;
        }

        // test TuningBuffer::get
        r = 0;
        for (size_t i = 0; i < REG_CNT; ++i) {
            const bool b_ok = (b.get(i) == REG_DATA[i]);
            if (!b_ok) {
                r = -1;
                break;
            }
        }
        if (r == 0) {
            LOGD("test internal storage, TuningBuffer::get --> [OK]");
        } else {
            LOGE("test internal storage, TuningBuffer::get --> [FAILED]");
            result |= -1;
        }

        // test TuningBuffer's dirty flags.
        r = 0;
        for (size_t i = 0; i < REG_CNT; ++i) {
            if (!b.isDirty(i)) {
                r = -1;
                break;
            }
        }
        if (r == 0) {
            LOGD("test internal storage, TuningBuffer's dirty flags --> [OK]");
        } else {
            LOGE("test internal storage, TuningBuffer's dirty flags --> " \
                "[FAILED]");
            result |= -1;
        }
    }
    {  // test internal storage, getChunk
        uint32_t target[REG_CNT] = {};
        TuningBuffer b(REG_CNT);
        for (size_t i = 0; i < REG_CNT; i++) b.set(i, REG_DATA[i]);

        b.getChunk(0, REG_CNT, target);
        int r0 = ::memcmp(b.getData(), target, REG_DATA_SIZE);

        ::memset(target, 0x0, REG_DATA_SIZE);
        b.getChunk(5, REG_CNT - 5, target);
        int r1 = ::memcmp(
                (b.getData() + 5),
                target,
                REG_DATA_SIZE  - ( 5 * sizeof(uint32_t)));

        if (r0 == 0 && 0 == r1) {
            LOGD("test internal storage, TuningBuffer::getChunk --> [OK]");
        } else {
            LOGE("test internal storage, TuningBuffer::getChunk --> [FAILED]");
            result |= -1;
        }
    }
    {  // test internal storage, setChunk
        TuningBuffer buf0(REG_CNT);
        TuningBuffer buf1(REG_CNT);

        // prepare buffer [0, 0, 0, 0, 0, DATA, DATA ...]
        uint32_t partial_data[REG_CNT] = {};
        for (size_t i = 5; i < REG_CNT; ++i) partial_data[i] = REG_DATA[i];

        buf0.setChunk(0, REG_CNT, REG_DATA);
        buf1.setChunk(5, REG_CNT - 5, REG_DATA + 5);

        int r0 = ::memcmp(buf0.getData(), REG_DATA, REG_DATA_SIZE);
        int r1 = ::memcmp(buf1.getData(), partial_data, REG_DATA_SIZE);

        if (r0 == 0 && 0 == r1) {
            LOGD("test interanl storage, TuningBuffer::setChunk --> [OK]");
        } else {
            LOGE("test internal storage, TuningBuffer::setChunk --> [FAILED]");
            result |= -1;
        }

        // checks dirty flags
        r0 = 0;
        r1 = 0;
        for (size_t i = 0; i < REG_CNT; ++i)
            if (!buf0.isDirty(i)) {
                r0 |= -1;
                break;
            }

        for (size_t i = 0; i < 5; ++i)  // should be not dirty
            if (buf1.isDirty(i)) {
                r1 |= -1;
                break;
            }

        for (size_t i = 5; i < REG_CNT; ++i)  // should be dirty
            if (!buf1.isDirty(i)) {
                r1 |= -1;
                break;
            }

        if (r0 == 0 && 0 == r1) {
            LOGD("test internal storage, dirty flags of setChunk --> [OK]");
        } else {
            LOGE("test internal storage, dirty flags of setChunk --> [FAILED]");
            result |= -1;
        }
    }
    {  // test markDirty
        TuningBuffer buf(REG_CNT);
        for (size_t i = 0; i < REG_CNT; ++i)
            buf.markDirty(i);

        int r = 0;
        for (size_t i = 0; i < REG_CNT; ++i)
            if (buf.isDirty(i) == false) {
                r = -1;
                break;
            }

        if (r == 0) {
            LOGD("test internal storage, TuningBuffer::markDirty --> [OK]");
        } else {
            LOGE("test internal storage, TuningBuffer::markDirty --> [FAILED]");
            result |= 1;
        }
    }
    {  // test clear
        uint32_t regs[REG_CNT] = {};
        ::memcpy(regs, REG_DATA, REG_DATA_SIZE);

        TuningBuffer buf0(REG_CNT);
        TuningBuffer buf1(regs, REG_CNT, TuningBuffer::kUseAlais);

        buf0.setChunk(0, REG_CNT, REG_DATA);
        buf0.clear();
        buf1.clear();

        int r = 0;
        for (size_t i = 0; i < REG_CNT; ++i) {
            if (buf0.get(i) != 0 || buf1.get(i) != 0) {
                r |= -1;
                break;
            }
            if (buf0.isDirty(i) || buf1.isDirty(i)) {
                r |= -1;
                break;
            }
            if (regs[i] != 0) {
                r |= -1;
                break;
            }
        }
        if (r == 0) {
            LOGD("test TuningBuffer::clear --> [OK]");
        } else {
            LOGE("test TuningBuffer::clear --> [FAILED]");
            result |= -1;
        }
    }
    {  // test operator ==
        TuningBuffer buf0(REG_CNT);
        TuningBuffer buf1(REG_CNT);
        buf0.setChunk(0, REG_CNT, REG_DATA);
        buf1.setChunk(0, REG_CNT, REG_DATA);
        if (buf0 == buf1) {
            LOGD("test operator == --> [OK]");
        } else {
            LOGE("test operator == --> [FAILED]");
            result |= -1;
        }
        if (!(buf0 != buf1)) {
            LOGD("test operator != --> [OK]");
        } else {
            LOGE("test operator != --> [FAILED]");
            result |= -1;
        }

        // copy operations
        TuningBuffer buf2(buf1);  // same size
        TuningBuffer buf4(REG_CNT);
        buf4 = buf1;
        if (buf2 == buf1 && buf1 == buf4) {
            LOGD("test copy operator, constructor --> [OK]");
        } else {
            LOGE("test copy operator, constructor --> [FAILED]");
            result |= -1;
        }

        TuningBuffer buf3(2 * REG_CNT);
        buf3 = buf1;  // different size copy
        if (buf3 == buf1) {
            LOGD("test copy operator (diff size) --> [OK]");
        } else {
            LOGE("test copy operator (diff size) --> [FAILED]");
            result |= -1;
        }

        // test from buffers which has storage or no storage to another
        uint32_t storage[2] = {gen_random_value(), gen_random_value()};
        TuningBuffer has_storage(REG_CNT);
        TuningBuffer buf_no_storage1(storage, REG_CNT);
        TuningBuffer buf_no_storage2(storage, REG_CNT);

        buf_no_storage1 = buf1;
        has_storage = buf_no_storage2;

        int r = ::memcmp(
                buf_no_storage1.getData(),
                buf1.getData(),
                REG_CNT * sizeof(uint32_t));
        if (r == 0) {
            LOGD("test copy from no storage to has storage --> [OK]");
        } else {
            LOGE("test copy from no storage to has storage --> [FAILED]");
            result |= -1;
        }

        r = ::memcmp(
                has_storage.getData(),
                buf_no_storage2.getData(),
                REG_CNT * sizeof(uint32_t));
        if (r == 0) {
            LOGD("test copy from has storage to no storage --> [OK]");
        } else {
            LOGE("test copy from has storage to no storage --> [FAILED]");
            result |= -1;
        }
    }
    {  // getTypeHint
        struct MyType {
            uint32_t a;
            uint32_t b;
            uint32_t c;
        };

        TuningBuffer tbuf(sizeof(dip_a_reg_t) / 4, typeid(dip_a_reg_t));
        TuningBuffer tbuf2(sizeof(MyType) / 4, typeid(MyType));
        bool test_ok = tbuf.castBufferType<MyType>() == 0  // buffer size ok
            && tbuf2.castBufferType<dip_a_reg_t>() != 0;  // buffer size not ok
        if (test_ok) {
            LOGD("test castBufferType --> [OK]");
        } else {
            LOGE("test castBufferType --> [FAILED]");
            result |= -1;
        }
    }
    {  // test editRegister, getRegister
        union register_a {
            struct {
                uint32_t bit00_19  : 20;
                uint32_t bit20_31  : 12;
            } Bits;
            uint32_t Raw;
        };

        struct test_reg {
            register_a          reg0;
            register_a          reg1;
        };

        TuningBuffer tbuf(REG_CNT, typeid(test_reg));
        TuningBuffer tbuf2(REG_CNT, typeid(test_reg));

        constexpr size_t idx = TuningBuffer::indexOf(&test_reg::reg1);
        tbuf.editRegister(&test_reg::reg1, idx)->Bits.bit20_31 = 10;
        // test EDIT_REGISTER
        EDIT_REGISTER(&tbuf2, test_reg, reg1)->Bits.bit20_31 = 10;

        if (tbuf.get(1) == 0xA00000 /* && tbuf2.get(1) == 0xA00000 */) {
            LOGD("test editRegister --> [OK]");
        } else {
            LOGE("test editRegister --> [FAILED]");
            LOGE("value   : %#x", tbuf.get(1));
            LOGE("expected: 0xa00000");
            result |= -1;
        }

        uint32_t value = reinterpret_cast<const test_reg*>(
                tbuf.getData())->reg1.Bits.bit20_31;

        if (10 == value) {
            LOGD("test getRegister --> [OK]");
        } else {
            LOGE("test getRegister --> [FAILED]");
            result |= -1;
        }
    }

    return result;
}


int test_TuningBuffer_registerTable() {
    int result = 0;

    std::unique_ptr<uint32_t[]> register_data(
            new uint32_t[sizeof(dip_a_reg_t) / 4],
            std::default_delete<uint32_t[]>());

    dip_a_reg_t* regs = reinterpret_cast<dip_a_reg_t*>(register_data.get());

    TuningBuffer tuning_buf(
            register_data.get(),
            sizeof(dip_a_reg_t) / 4,
            TuningBuffer::kUseAlais);


    constexpr size_t IDX_OBC_D1A = TuningBuffer::indexOf(
            &dip_a_reg_t::OBC_D1A_OBC_DBS);

    constexpr size_t IDX_NR3D_D1A = TuningBuffer::indexOf(
            &dip_a_reg_t::NR3D_D1A_NR3D_NR3D_VIPI_SIZE);

    const uint32_t val1 = std::rand();
    const uint32_t val2 = std::rand();

    tuning_buf.set(IDX_OBC_D1A, val1);
    tuning_buf.set(IDX_NR3D_D1A, val2);

    const bool test_ok = (regs->OBC_D1A_OBC_DBS.Raw == val1)
        && (regs->NR3D_D1A_NR3D_NR3D_VIPI_SIZE.Raw == val2);

    if (test_ok) {
        LOGD("test alias to register structure --> [OK]");
    } else {
        LOGE("test alias to register structure --> [FAILED]");
        result |= -1;
    }

    {  // test TuningBuffer::offset, TuningBuffer::count
        bool test_ok =
          TuningBuffer::offsetOf(&dip_a_reg_t::NR3D_D1A_NR3D_NR3D_VIPI_SIZE) ==
          offsetof(dip_a_reg_t, NR3D_D1A_NR3D_NR3D_VIPI_SIZE);
        test_ok =
          TuningBuffer::indexOf(&dip_a_reg_t::NR3D_D1A_NR3D_NR3D_VIPI_SIZE) ==
          offsetof(dip_a_reg_t, NR3D_D1A_NR3D_NR3D_VIPI_SIZE) / 4;

        if (test_ok) {
          LOGD("test TuningBuffer's offset/count --> [OK]");
        } else {
          LOGE("test TuningBuffer's offset/count --> [FAILED]");
          result |= -1;
        }
    }
    return result;
}

