LOCAL_PATH := $(call my-dir)

########## internal header library ##########
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam_ipc_internal_headers
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk
LOCAL_EXPORT_C_INCLUDE_DIRS := $(LOCAL_PATH)/include

include $(MTKCAM_BUILD_HEADER_LIBRARY)


########## shared library ##########
include $(CLEAR_VARS)

LOCAL_MODULE := libmtkcam_ipc_core
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

LOCAL_SRC_FILES := \
	EventHandler.cpp \
	SocketEventHandler.cpp \
	DequeHandler.cpp \
	DefaultReactor.cpp \
	UnixDomainSocket.cpp \
	CBRegistry.cpp \
	CountingSemaphore.cpp \
	Message.cpp \
	MessageHandler.cpp \
	MessageLoop.cpp \
	MessageQueue.cpp \
	MessageTable.cpp \
	Poller.cpp \
	IPCServer.cpp \
	IPCClient.cpp \
	IPCDummyServer.cpp \
	IPCDummyClient.cpp \
	utils/Thread.cpp \
	utils/ThreadPool.cpp \
	utils/CommandLineUtils.cpp \
	utils/Log.cpp \
	utils/Process.cpp \
	utils/Time.cpp

LOCAL_HEADER_LIBRARIES := \
	libmtkcam_core_headers \
	libmtkcam_ipc_wrapper_common_headers \
	libmtkcam_ipc_wrapper_mtk_headers \
	libmtkcam_ipc_internal_headers \
  libmtkcam_ipc_wrapper_dummy_headers \

LOCAL_EXPORT_HEADER_LIBRARY_HEADERS := \
	libmtkcam_core_headers \
	libmtkcam_ipc_internal_headers

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libcutils \
	libmtkcam_sysutils \
	libmtkcam_ipc_wrapper_mtk_server \
	libmtkcam.debugwrapper \
	libmtkcam_ulog

LOCAL_CPPFLAGS := -Werror

include $(MTKCAM_SHARED_LIBRARY)

########## client executable ##########
include $(CLEAR_VARS)

LOCAL_MODULE := main_client_test
LOCAL_MODULE_TAGS := tests
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

LOCAL_SRC_FILES := \
	tests/TestBase.cpp \
	tests/async.cpp \
	tests/poller.cpp \
	tests/reactor.cpp \
	tests/thread.cpp \
	tests/thread_pool.cpp \
	tests/message.cpp \
	tests/message_queue.cpp \
	tests/main_client.cpp \
	tests/unix_domain_socket.cpp

LOCAL_HEADER_LIBRARIES := \
	mtkcam_interfaces_headers

LOCAL_STATIC_LIBRARIES := \
	libgtest

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libcutils \
	libmtkcam_ipc_core \
	libmtkcam_sysutils \
	libmtkcam.debugwrapper \
	libmtkcam_ulog

LOCAL_CPPFLAGS := -Werror

#include $(MTKCAM_BUILD_NATIVE_TEST)

########## process test executable ##########
include $(CLEAR_VARS)

LOCAL_MODULE := main_process_test
LOCAL_MODULE_TAGS := tests
LOCAL_PROPRIETARY_MODULE := true
LOCAL_MODULE_OWNER := mtk

LOCAL_SRC_FILES := \
	tests/TestBase.cpp \
	tests/process.cpp \
	tests/main_process.cpp

LOCAL_HEADER_LIBRARIES := \
	libmtkcam_ipc_internal_headers \
	mtkcam_interfaces_headers

LOCAL_STATIC_LIBRARIES := \
	libgtest

LOCAL_SHARED_LIBRARIES := \
	liblog \
	libmtkcam_ipc_core \
	libmtkcam_sysutils \
	libmtkcam.debugwrapper \
	libmtkcam_ulog

LOCAL_CPPFLAGS := -Werror

#include $(MTKCAM_BUILD_NATIVE_TEST)

include $(call all-makefiles-under,$(LOCAL_PATH))
