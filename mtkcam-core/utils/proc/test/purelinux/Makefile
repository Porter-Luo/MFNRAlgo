CC := ~/toolchain/clang/bin/clang++
TEST_EXE := proc_test proc_demo smeta_test util_test
INCLUDE := -I. -I ../../../../../mtkcam-interfaces/include
CFLAGS := -g -lpthread $(INCLUDE) -DPURE_LINUX_TEST
SRC_PATH := ../..
TEST_PATH := ..
CPPLINT := /proj/srv_mm_mm3_camera_sw/sw/cpplint/chromium/cpplint.py

build_start:
	-rm core
	@echo =======================================================================

all: test dptz

new: build_start clean all

test: build_start $(TEST_EXE)

.PHONY: $(TEST_EXE) dptz clean check_format build_start

libmtkcam_proc.o: build_start
	$(CC) -c -o $@ $(CFLAGS) $(SRC_PATH)/Arbitrator.cpp

proc_test: build_start libmtkcam_proc.o
	$(CC) -o $@ $(CFLAGS) $(TEST_PATH)/ProcTest.cpp libmtkcam_proc.o

proc_demo: build_start libmtkcam_proc.o
	$(CC) -o $@ $(CFLAGS) $(TEST_PATH)/ProcDemo.cpp libmtkcam_proc.o

smeta_test: build_start libmtkcam_proc.o
	$(CC) -o $@ $(CFLAGS) $(TEST_PATH)/SMetaTest.cpp libmtkcam_proc.o

util_test: build_start libmtkcam_proc.o
	$(CC) -o $@ $(CFLAGS) $(TEST_PATH)/UtilTest.cpp libmtkcam_proc.o

dptz: build_start libmtkcam_proc.o
	$(CC) -o $@ $(CFLAGS) $(TEST_PATH)/ProcDptzSkeleton.cpp $(TEST_PATH)/ProcSimuPlus.cpp libmtkcam_proc.o


clean:
	- rm $(TEST_EXE) dptz libmtkcam_proc.o core

check_format:
	$(CPPLINT) ../../../../../mtkcam-interfaces/include/mtkcam-interfaces/utils/proc
	$(CPPLINT) $(SRC_PATH)
