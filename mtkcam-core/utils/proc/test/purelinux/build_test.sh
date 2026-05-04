#!/bin/bash
TOOLCHAIN_PATH=~/toolchain/clang/bin/
INCLUDE_PATH=../../../../../mtkcam-interfaces/include
if [ "$1" = "clean" ]
then
    rm proc_test
    rm proc_demo
    rm smeta_test
    rm dptz
elif [ "$1" == "dptz" ]
then
    echo "========================================================================"
    $TOOLCHAIN_PATH/clang++ -D PURE_LINUX_TEST -I. -I $INCLUDE_PATH -g -lpthread -o dptz ../ProcDptzSkeleton.cpp ../ProcSimuPlus.cpp
else
    echo "========================================================================"
    $TOOLCHAIN_PATH/clang++ -D PURE_LINUX_TEST -I. -I $INCLUDE_PATH -g -lpthread -o proc_test ../ProcTest.cpp
    if [ "$?" -eq 0 ]
    then
        $TOOLCHAIN_PATH/clang++ -D PURE_LINUX_TEST -I. -I $INCLUDE_PATH -g -lpthread -o proc_demo ../ProcDemo.cpp
        $TOOLCHAIN_PATH/clang++ -D PURE_LINUX_TEST -I. -I $INCLUDE_PATH -g -lpthread -o smeta_test ../SMetaTest.cpp
    fi
fi
