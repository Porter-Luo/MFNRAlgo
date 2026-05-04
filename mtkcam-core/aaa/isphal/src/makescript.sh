#!/bin/bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"

CC="g++ --std=c++1y -Wall -O3"
INCLUDES="-I$DIR/../include -I$DIR/include"
CFLAGS=-DMTK_ISPHAL_VERSION=0x00010000
LFLAGS=
LIBS=

# /src/utils/*
TEST_UTILS_SRC="$DIR/utils/test/test.cpp"
UTILS_SRC="$UTILS_SRC $DIR/utils/BaseObject.cpp"
UTILS_SRC="$UTILS_SRC $DIR/utils/Buffer.cpp"
UTILS_SRC="$UTILS_SRC $DIR/utils/ImageBuffer.cpp"
UTILS_SRC="$UTILS_SRC $DIR/utils/Properties.cpp"
UTILS_SRC="$UTILS_SRC $DIR/utils/StatisticBuffer.cpp"
UTILS_SRC="$UTILS_SRC $DIR/utils/TuningBuffer.cpp"

# /src/v1/0/*
TEST_ISPBLOCK_SRC="$DIR/v1/0/ispblocks/test/test.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/HwBlock.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/HwBlockEE.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/HwBlockOBC.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/HwBlockBPC.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/HwBlockLSC.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/HwBlockTopEnable.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/SwBlock.cpp"
ISPBLOCK_SRC="$ISPBLOCK_SRC $DIR/v1/0/ispblocks/SwBlockDCE.cpp"

# /src/v1/*
TEST_TUNINGCONTROLFLOW_SRC="$DIR/v1/test/test_tuningcontrolflow.cpp"
TUNINGCONTROLFLOW_SRC="$TUNINGCONTROLFLOW_SRC $DIR/v1/TuningControlFlow.cpp"
TUNINGCONTROLFLOW_SRC="$TUNINGCONTROLFLOW_SRC $DIR/v1/HalIspImp.cpp"


# utils
echo "------------------------ utils ---------------------------------"
$CC $CFLAGS -o $DIR/test_utils $INCLUDES $UTILS_SRC $TEST_UTILS_SRC

# ispblocks
echo "---------------------- ispblocks -------------------------------"
$CC $CFLAGS -o $DIR/test_ispblocks $INCLUDES $UTILS_SRC $ISPBLOCK_SRC $TEST_ISPBLOCK_SRC

# tuning control flow
echo "------------------ tuningcontrolflow ---------------------------"
$CC $CFLAGS -o $DIR/test_tuningcontrolflow $INCLUDES $UTILS_SRC $ISPBLOCK_SRC $TUNINGCONTROLFLOW_SRC $TEST_TUNINGCONTROLFLOW_SRC

