.PHONY: all clean
all: test_run

LOG_FILE := log

CC := LANG=C g++
CFLAGS :=
CFLAGS += -std=c++17
CFLAGS += -I../../../../../include
CFLAGS += -I../../../../../../mtkcam-interfaces/include
CFLAGS += -I../../core
CFLAGS += -I../../../
CFLAGS += -Wall -Werror
CFLAGS += -DHOST_BUILD

HEADER :=
HEADER += test_log.h test_pipe.h test_pool.h
HEADER += ../../core/include/IOUtil.h
HEADER += ../../core/include/IOUtil_t.h
HEADER += NextIO.h
HEADER += ../NextIO_Demand.h
HEADER += ../NextIO_Request.h
HEADER += ../NextIO_ReqInfo.h
HEADER += ../NextIO_StreamOutMap.h
HEADER += ../NextIO_StreamSet.h
HEADER += ../NextIO_Type.h

SRC :=
SRC += main.cpp
SRC += test_pipe.cpp test_pool.cpp
SRC += NextIO.cpp
SRC += ../NextIO_Demand.cpp
SRC += ../NextIO_Request.cpp
SRC += ../NextIO_ReqInfo.cpp
SRC += ../NextIO_StreamOutMap.cpp
SRC += ../NextIO_StreamSet.cpp
SRC += ../NextIO_Type.cpp

test_run: $(SRC) $(HEADER)
	$(CC) $(CFLAGS) -o $@ $(SRC) 2>&1 | tee $(LOG_FILE)

clean:
	rm -f test_run $(LOG_FILE)
