/**
 * @file test_framebus_server.cpp
 * @brief Tests for src/ir_camera/framebus_server.hpp socket ownership.
 *
 * A second de_ir_camera started with the same framebus socket_dir must
 * not unlink the channel sockets of the running instance. A stale socket
 * file from a crashed run must still be replaced.
 *
 * Build & run:  make -C test && ./test/test_framebus_server
 */

#include <chrono>
#include <cstdlib>
#include <future>
#include <iostream>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include "../src/ir_camera/framebus_server.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

using de::framebus::CFrameBusProducer;
using de::ir_camera::CFrameBusChannelServer;

static bool exists(const std::string& path)
{
    struct stat st {};
    return ::stat(path.c_str(), &st) == 0;
}

static bool connects(const std::string& path)
{
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
    const bool ok = ::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0;
    ::close(fd);
    return ok;
}

static bool startRing(CFrameBusProducer& ring)
{
    CFrameBusProducer::Config config;
    config.width = 32;
    config.height = 24;
    config.format = de::framebus::FRAME_FORMAT_I420;
    config.slot_count = 2;
    return ring.start(config);
}

static std::string makeDir()
{
    char tmpl[] = "/tmp/test_framebus_server_XXXXXX";
    const char* dir = ::mkdtemp(tmpl);
    return dir ? std::string(dir) : std::string();
}

// second server on a live socket dir: refused, the first keeps its socket
static bool testSecondInstanceKeepsLiveSocket()
{
    const std::string dir = makeDir();
    ASSERT_TRUE(!dir.empty());
    const std::string path = dir + "/thermal.sock";

    CFrameBusProducer ring_a, ring_b;
    ASSERT_TRUE(startRing(ring_a));
    ASSERT_TRUE(startRing(ring_b));

    CFrameBusChannelServer first;
    ASSERT_TRUE(first.start(dir));
    ASSERT_TRUE(first.addChannel("thermal", &ring_a, 32, 24, de::framebus::FRAME_FORMAT_I420));
    ASSERT_TRUE(connects(path));

    {
        CFrameBusChannelServer second;
        ASSERT_TRUE(second.start(dir));
        ASSERT_TRUE(!second.addChannel("thermal", &ring_b, 32, 24, de::framebus::FRAME_FORMAT_I420));
        second.stop();  // must not unlink the first server's socket
    }

    ASSERT_TRUE(exists(path));
    ASSERT_TRUE(connects(path));

    first.stop();
    ASSERT_TRUE(!exists(path));
    ring_a.stop();
    ring_b.stop();
    ::rmdir(dir.c_str());
    return true;
}

// a socket file that nobody serves is stale: it is replaced
static bool testStaleSocketIsReplaced()
{
    const std::string dir = makeDir();
    ASSERT_TRUE(!dir.empty());
    const std::string path = dir + "/fused.sock";

    {
        int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        struct sockaddr_un addr {};
        addr.sun_family = AF_UNIX;
        std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
        ASSERT_TRUE(::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0);
        ::close(fd);  // file stays, no listener: like a crashed run
    }
    ASSERT_TRUE(exists(path));
    ASSERT_TRUE(!connects(path));

    CFrameBusProducer ring;
    ASSERT_TRUE(startRing(ring));
    CFrameBusChannelServer server;
    ASSERT_TRUE(server.start(dir));
    ASSERT_TRUE(server.addChannel("fused", &ring, 32, 24, de::framebus::FRAME_FORMAT_I420));
    ASSERT_TRUE(connects(path));

    server.stop();
    ring.stop();
    ::rmdir(dir.c_str());
    return true;
}

// stop() must return while a consumer still holds its channel socket,
// and the consumer must see EOF (= ring gone). Before the fix the
// session thread blocked in recv() and stop() hung in the join.
static bool testStopWithConnectedConsumer()
{
    const std::string dir = makeDir();
    ASSERT_TRUE(!dir.empty());
    const std::string path = dir + "/fused.sock";

    CFrameBusProducer ring;
    ASSERT_TRUE(startRing(ring));
    CFrameBusChannelServer server;
    ASSERT_TRUE(server.start(dir));
    ASSERT_TRUE(server.addChannel("fused", &ring, 32, 24, de::framebus::FRAME_FORMAT_I420));

    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
    ASSERT_TRUE(::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0);

    de::ir_camera::channel_wire::FrameBusChannelRequest request {};
    request.magic = de::ir_camera::channel_wire::kMagicChannelRequest;
    request.version = de::ir_camera::channel_wire::kProtoVersion;
    std::strncpy(request.who, "test", sizeof(request.who) - 1);
    ASSERT_TRUE(::send(fd, &request, sizeof(request), 0) == static_cast<ssize_t>(sizeof(request)));

    // read the reply header and the fd message so the session reaches
    // its hold loop
    de::ir_camera::channel_wire::FrameBusChannelReply reply {};
    size_t got = 0;
    while (got < sizeof(reply))
    {
        ssize_t n = ::recv(fd, reinterpret_cast<uint8_t*>(&reply) + got, sizeof(reply) - got, 0);
        ASSERT_TRUE(n > 0);
        got += static_cast<size_t>(n);
    }
    ASSERT_TRUE(reply.result == 0);
    char byte = 0;
    char control[CMSG_SPACE(sizeof(int))];
    struct iovec iov { &byte, 1 };
    struct msghdr msg {};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof(control);
    ASSERT_TRUE(::recvmsg(fd, &msg, 0) == 1);
    struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
    if (cmsg != nullptr && cmsg->cmsg_type == SCM_RIGHTS)
    {
        int ring_fd = -1;
        std::memcpy(&ring_fd, CMSG_DATA(cmsg), sizeof(int));
        ::close(ring_fd);
    }

    auto stopped = std::async(std::launch::async, [&server]() { server.stop(); });
    if (stopped.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
    {
        std::cerr << "ASSERTION FAILED: stop() hangs with a connected consumer" << std::endl;
        std::_Exit(EXIT_FAILURE);  // the hung join cannot be undone
    }

    ssize_t n = ::recv(fd, &byte, 1, 0);
    ASSERT_TRUE(n == 0);  // consumer sees EOF
    ::close(fd);
    ring.stop();
    ::rmdir(dir.c_str());
    return true;
}

int main()
{
    int failed = 0;
    struct { const char* name; bool (*fn)(); } tests[] = {
        {"second instance keeps the live socket", testSecondInstanceKeepsLiveSocket},
        {"stale socket is replaced", testStaleSocketIsReplaced},
        {"stop returns with a connected consumer", testStopWithConnectedConsumer},
    };
    for (auto& t : tests)
    {
        const bool ok = t.fn();
        std::cout << (ok ? "PASS " : "FAIL ") << t.name << std::endl;
        if (!ok) ++failed;
    }
    std::cout << (failed ? "SOME TESTS FAILED" : "ALL TESTS PASSED") << std::endl;
    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
