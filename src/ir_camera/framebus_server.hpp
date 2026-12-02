#ifndef FRAMEBUS_SERVER_H_
#define FRAMEBUS_SERVER_H_

/**
 * @file framebus_server.hpp
 * @brief Channel-socket server for de_ir_camera (GL-0408): the producer
 *        side of the group-B protocol (de_framebus/PROTOCOL.md). Owns
 *        one unix stream socket per published ring under a socket
 *        directory, answers FrameBusChannelRequest with
 *        FrameBusChannelReply and passes the ring memfd with
 *        SCM_RIGHTS. The socket then stays open; the consumer reads
 *        frames straight from the shared-memory ring.
 *
 *        de_ir_camera serves its own channel sockets instead of
 *        registering rings with de_capture: the thermal and fused
 *        images are derived products, not camera captures, so the
 *        capture manager's route/policy model does not apply to them.
 *        The handshake is the documented de_common protocol, so any
 *        existing frame-bus consumer (de_camera, de_tracker,
 *        de_perceive, de_consume) connects unchanged.
 *
 *        One accept thread takes connections; each connection then
 *        lives in its own session thread for the handshake and the
 *        EOF watch, so a stalled consumer never blocks the accept
 *        loop.
 *
 *        Every request is answered with the ring's native geometry:
 *        de_ir_camera publishes one ring per channel and has no
 *        profile-ring machinery.
 *
 *        Header-only so the module needs no new build entry, same
 *        pattern as framebus_channel.hpp. No OpenCV types.
 */

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <deque>
#include <mutex>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>
#include <fcntl.h>

#include "../de_common/de_framebus/frame_bus_producer.hpp"
#include "framebus_channel.hpp"

namespace de
{
namespace ir_camera
{

class CFrameBusChannelServer
{
public:
    CFrameBusChannelServer() = default;
    ~CFrameBusChannelServer() { stop(); }

    CFrameBusChannelServer(const CFrameBusChannelServer&) = delete;
    CFrameBusChannelServer& operator=(const CFrameBusChannelServer&) = delete;

    /**
     * @brief Create the socket directory and start the accept thread.
     *        Channels can be added before or after start().
     */
    bool start(const std::string& socket_dir)
    {
        if (m_running.load()) return true;
        m_socket_dir = socket_dir;

        struct stat st {};
        if (::stat(socket_dir.c_str(), &st) != 0)
        {
            if (::mkdir(socket_dir.c_str(), 0777) != 0)
            {
                std::cerr << "framebus server: cannot create socket dir "
                          << socket_dir << ": " << strerror(errno) << std::endl;
                return false;
            }
        }

        m_running.store(true);
        m_accept_thread = std::thread([this]() { acceptLoop(); });
        return true;
    }

    /**
     * @brief Publish one producer ring on `<socket_dir>/<name>.sock`.
     *        Must be called before consumers connect; late channels are
     *        picked up by the accept loop on the next poll round.
     */
    bool addChannel(const std::string& name, de::framebus::CFrameBusProducer* producer,
                    uint32_t width, uint32_t height, uint32_t format)
    {
        if (producer == nullptr || !producer->running()) return false;

        Channel channel;
        channel.name = name;
        channel.producer = producer;
        channel.width = width;
        channel.height = height;
        channel.format = format;
        channel.path = m_socket_dir + "/" + name + ".sock";
        channel.listen_fd = createListenSocket(channel.path);
        if (channel.listen_fd < 0) return false;

        std::lock_guard<std::mutex> lock(m_channels_mutex);
        m_channels.push_back(std::move(channel));
        return true;
    }

    void stop()
    {
        if (!m_running.exchange(false))
        {
            // still unlink sockets when channels were added but start never ran
        }

        {
            std::lock_guard<std::mutex> lock(m_channels_mutex);
            for (Channel& channel : m_channels)
            {
                if (channel.listen_fd >= 0)
                {
                    ::close(channel.listen_fd);
                    channel.listen_fd = -1;
                }
                ::unlink(channel.path.c_str());
            }
            m_channels.clear();
        }

        if (m_accept_thread.joinable()) m_accept_thread.join();

        // a session thread blocks in recv() until its consumer closes;
        // shut the sockets down so the joins below cannot hang while a
        // consumer stays connected. The consumer sees EOF = ring gone.
        {
            std::lock_guard<std::mutex> lock(m_sessions_mutex);
            for (int fd : m_session_fds) ::shutdown(fd, SHUT_RDWR);
        }

        for (std::thread& session : m_session_threads)
        {
            if (session.joinable()) session.join();
        }
        m_session_threads.clear();
    }

    bool running() const { return m_running.load(); }

private:
    struct Channel
    {
        std::string name;
        std::string path;
        int listen_fd = -1;
        de::framebus::CFrameBusProducer* producer = nullptr;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t format = 0;
    };

    /**
     * True when a live process accepts connections on @p path. A second
     * de_ir_camera started with the same socket dir must not unlink the
     * sockets of the running one: the running instance would keep its
     * rings but no consumer could ever reach them again.
     */
    static bool socketIsServed(const struct sockaddr_un& addr)
    {
        int probe = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (probe < 0) return false;
        const bool served = ::connect(probe, reinterpret_cast<const struct sockaddr*>(&addr),
                                      sizeof(addr)) == 0;
        ::close(probe);
        return served;
    }

    int createListenSocket(const std::string& path)
    {
        struct sockaddr_un addr {};
        addr.sun_family = AF_UNIX;
        if (path.size() >= sizeof(addr.sun_path))
        {
            std::cerr << "framebus server: socket path too long: " << path << std::endl;
            return -1;
        }
        std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);

        if (socketIsServed(addr))
        {
            std::cerr << "framebus server: " << path
                      << " is served by another running process - not taking it over"
                      << std::endl;
            return -1;
        }
        ::unlink(path.c_str());  // stale socket from a crashed run

        int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (fd < 0) return -1;

        if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0)
        {
            std::cerr << "framebus server: bind " << path << ": " << strerror(errno) << std::endl;
            ::close(fd);
            return -1;
        }
        if (::listen(fd, 8) < 0)
        {
            std::cerr << "framebus server: listen " << path << ": " << strerror(errno) << std::endl;
            ::close(fd);
            ::unlink(path.c_str());
            return -1;
        }

        // nonblocking so the accept loop stays responsive on stop()
        int flags = ::fcntl(fd, F_GETFL, 0);
        ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
        return fd;
    }

    void acceptLoop()
    {
        while (m_running.load())
        {
            // collect the listen fds every round: channels added after
            // start() join the poll set without a restart
            std::vector<std::pair<int, Channel*>> listeners;
            {
                std::lock_guard<std::mutex> lock(m_channels_mutex);
                for (Channel& channel : m_channels)
                {
                    if (channel.listen_fd >= 0)
                        listeners.push_back({channel.listen_fd, &channel});
                }
            }

            if (listeners.empty())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }

            std::vector<struct pollfd> pollfds(listeners.size());
            for (size_t i = 0; i < listeners.size(); ++i)
            {
                pollfds[i].fd = listeners[i].first;
                pollfds[i].events = POLLIN;
                pollfds[i].revents = 0;
            }

            int ready = ::poll(pollfds.data(), pollfds.size(), 100);
            if (ready <= 0) continue;

            for (size_t i = 0; i < pollfds.size(); ++i)
            {
                if (!(pollfds[i].revents & POLLIN)) continue;
                int client = ::accept(listeners[i].first, nullptr, nullptr);
                if (client < 0) continue;
                {
                    std::lock_guard<std::mutex> lock(m_sessions_mutex);
                    m_session_fds.push_back(client);
                }

                Channel channel_copy = *listeners[i].second;
                m_session_threads.emplace_back(
                    [this, client, channel_copy]() {
                        sessionLoop(client, channel_copy);
                    });
            }
        }
    }

    /**
     * @brief One consumer connection: read the request, answer with the
     *        ring hello + geometry, pass the memfd, then hold the
     *        socket until EOF. The fd stays open in the producer; the
     *        consumer maps its own copy.
     */
    void sessionLoop(int client_fd, const Channel& channel)
    {
        const std::string& channel_name = channel.name;
        channel_wire::FrameBusChannelRequest request {};
        if (closedBeforeRequest(client_fd, 5000))
        {
            // a liveness probe (socketIsServed) from another instance -
            // not an error, no log line
            closeSession(client_fd);
            return;
        }
        if (!readFull(client_fd, &request, sizeof(request), 5000)
            || request.magic != channel_wire::kMagicChannelRequest)
        {
            std::cerr << "framebus server: bad channel request on "
                      << channel_name << std::endl;
            closeSession(client_fd);
            return;
        }

        channel_wire::FrameBusChannelReply reply {};
        channel.producer->fillHello(reply.hello);
        reply.result = 0;
        reply.wake = 0;
        reply.width = channel.width;
        reply.height = channel.height;
        reply.format = channel.format;
        reply.fps = 0;  // native rate: the producer writes as fast as the pipeline runs
        std::strncpy(reply.cam_id, "de_ir_camera", sizeof(reply.cam_id) - 1);

        if (!writeFull(client_fd, &reply, sizeof(reply)))
        {
            closeSession(client_fd);
            return;
        }

        if (!sendFd(client_fd, channel.producer->shmFd()))
        {
            std::cerr << "framebus server: fd passing failed on "
                      << channel_name << ": " << strerror(errno) << std::endl;
            closeSession(client_fd);
            return;
        }

        char who[33] = {0};
        std::memcpy(who, request.who, 32);
        std::cout << "framebus server: consumer '" << who << "' connected on channel '"
                  << channel_name << "' (" << reply.width << "x" << reply.height
                  << " fmt " << reply.format << ")" << std::endl;

        // hold the socket: EOF tells the consumer the ring is gone.
        // drain bytes so a misbehaving consumer cannot fill the buffer.
        char drain[64];
        while (m_running.load())
        {
            ssize_t n = ::recv(client_fd, drain, sizeof(drain), 0);
            if (n == 0) break;                    // consumer gone
            if (n < 0)
            {
                if (errno == EINTR) continue;
                break;
            }
        }
        closeSession(client_fd);
    }

    /** Forget and close one session socket (under the lock, so stop()
     *  never shuts down an fd number the kernel already reused). */
    void closeSession(int client_fd)
    {
        std::lock_guard<std::mutex> lock(m_sessions_mutex);
        for (auto it = m_session_fds.begin(); it != m_session_fds.end(); ++it)
        {
            if (*it == client_fd)
            {
                m_session_fds.erase(it);
                break;
            }
        }
        ::close(client_fd);
    }

    /** True when the peer closed the connection without sending a byte. */
    static bool closedBeforeRequest(int fd, int timeout_ms)
    {
        struct pollfd pfd { fd, POLLIN, 0 };
        if (::poll(&pfd, 1, timeout_ms) <= 0) return false;
        uint8_t byte = 0;
        ssize_t n;
        do {
            n = ::recv(fd, &byte, 1, MSG_PEEK);
        } while (n < 0 && errno == EINTR);
        return n == 0;
    }

    static bool readFull(int fd, void* buffer, size_t bytes, int timeout_ms)
    {
        // bounded wait so a half-connected consumer cannot hold the
        // session thread forever
        struct pollfd pfd { fd, POLLIN, 0 };
        int ready = ::poll(&pfd, 1, timeout_ms);
        if (ready <= 0) return false;

        size_t got = 0;
        while (got < bytes)
        {
            ssize_t n = ::recv(fd, static_cast<uint8_t*>(buffer) + got, bytes - got, 0);
            if (n <= 0)
            {
                if (n < 0 && errno == EINTR) continue;
                return false;
            }
            got += static_cast<size_t>(n);
        }
        return true;
    }

    static bool writeFull(int fd, const void* buffer, size_t bytes)
    {
        size_t sent = 0;
        while (sent < bytes)
        {
            ssize_t n = ::send(fd, static_cast<const uint8_t*>(buffer) + sent, bytes - sent, MSG_NOSIGNAL);
            if (n <= 0)
            {
                if (n < 0 && errno == EINTR) continue;
                return false;
            }
            sent += static_cast<size_t>(n);
        }
        return true;
    }

    /** one control byte with the fd attached as SCM_RIGHTS ancillary data */
    static bool sendFd(int socket_fd, int payload_fd)
    {
        char byte = 0;
        struct iovec iov { &byte, 1 };

        alignas(struct cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {0};

        struct msghdr msg {};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);

        struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(sizeof(int));
        std::memcpy(CMSG_DATA(cmsg), &payload_fd, sizeof(int));

        return ::sendmsg(socket_fd, &msg, MSG_NOSIGNAL) == 1;
    }

private:
    std::string m_socket_dir;
    std::atomic<bool> m_running{false};
    std::thread m_accept_thread;
    std::vector<std::thread> m_session_threads;
    std::mutex m_sessions_mutex;
    std::vector<int> m_session_fds;
    std::mutex m_channels_mutex;
    std::deque<Channel> m_channels;
};

} // namespace ir_camera
} // namespace de

#endif // FRAMEBUS_SERVER_H_
