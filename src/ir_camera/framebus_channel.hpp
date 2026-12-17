#ifndef FRAMEBUS_CHANNEL_H_
#define FRAMEBUS_CHANNEL_H_

/**
 * @file framebus_channel.hpp
 * @brief de_capture channel-socket client for de_ir_camera (GL-0407):
 *        a consumer of the de_capture group-B protocol
 *        (de_framebus/PROTOCOL.md). Connects to the channel socket,
 *        sends FrameBusChannelRequest, maps the ring memfd the manager
 *        hands back and exposes the newest slot under the per-slot
 *        seqlock.
 *
 *        The vendored de::framebus::CFrameBusClient cannot be used
 *        here: its connect() speaks the AN-0196 producer handshake
 *        (hello first), while a channel socket waits for the
 *        consumer's request first. The ring read below follows the
 *        same seqlock + futex-wait discipline as frame_bus_client.cpp
 *        and as the de_tracker port of this file
 *        (framebus_channel.hpp, CA-0059) and the de_camera port
 *        (webrtc_framebus_source.hpp, CA-0058).
 *
 *        The reply cam_id names the camera behind the channel right
 *        now: a route change closes the socket, and the cam_id that
 *        comes back on the reconnect tells the consumer the feed is a
 *        different camera.
 *
 *        Header-only so the backends need no new build entry. No
 *        OpenCV types - the caller converts the payload to a Mat.
 */

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <string>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#if defined(__linux__)
#include <climits>
#include <linux/futex.h>
#include <sys/syscall.h>
#endif

#include "../de_common/de_framebus/frame_bus.hpp"
#include "../de_common/de_platform/de_clock.hpp"

namespace de
{
namespace ir_camera
{
namespace channel_wire
{

// ---- wire copy of de_capture capture_proto.hpp (group B). Keep in
// ---- sync; ids and sizes are fixed by de_framebus/PROTOCOL.md. -------

inline constexpr uint32_t kMagicChannelRequest = 0x43424644;  // 'DFBC'
inline constexpr uint32_t kProtoVersion        = 1;

/** consumer -> manager, immediately after connect. All-zero profile
 *  fields ask for the camera's native (full-resolution) ring. */
struct FrameBusChannelRequest
{
    uint32_t magic;      // kMagicChannelRequest
    uint32_t version;    // kProtoVersion
    uint32_t width;      // requested width,  0 = native
    uint32_t height;     // requested height, 0 = native
    uint32_t format;     // FrameFormat,      0 = native
    uint32_t fps;        // requested max fps,0 = native rate
    char     who[32];    // consumer tag for logs, NUL-padded
};

/** manager -> consumer reply header. result < 0 = refused, socket is
 *  closed and no fd message follows. On success one byte arrives with
 *  SCM_RIGHTS carrying fd[0] = ring memfd. */
struct FrameBusChannelReply
{
    de::framebus::FrameBusHello hello;
    int32_t  result;
    uint32_t wake;
    uint32_t width, height, format, fps;  // profile actually served
    char     cam_id[64];                  // camera behind the channel now
};

static_assert(sizeof(FrameBusChannelRequest) == 56,  "channel request must stay 56 bytes");
static_assert(sizeof(FrameBusChannelReply)   == 120, "channel reply must stay 120 bytes");

} // namespace channel_wire


/**
 * @brief Zero-copy view of the newest slot, same contract as
 *        de::framebus::FrameView. Copy or use the payload first, then
 *        call stillValid() - false means the producer rewrote the slot
 *        during the read; discard what was taken.
 */
struct FrameBusChannelView
{
    const de::framebus::FrameBusSlotHeader* header      = nullptr;
    const uint8_t*                        payload     = nullptr;
    size_t                                payload_len = 0;
    uint64_t                              seq         = 0;
    uint64_t                              tm_capture  = 0;   // monotonic us
    bool                                  torn        = false;
};


/**
 * @brief Channel-socket consumer of the de_capture frame bus.
 *
 *        connect() runs the request/reply/fd handshake once; EOF is the
 *        only steady-state signal - the manager closes the socket on a
 *        route change or when the ring behind the channel is replaced
 *        (worker restart). reconnect() gets the fresh ring.
 *
 *        servedCamId() is the cam_id of the reply currently mapped.
 *        consumeRouteChanged() is true once when the reply's cam_id
 *        differs from the one of the connection before - the manager
 *        moved the route to another camera.
 */
class CFrameBusChannelClient
{
public:
    CFrameBusChannelClient () = default;
    ~CFrameBusChannelClient () { close(); }

    CFrameBusChannelClient (const CFrameBusChannelClient&)            = delete;
    CFrameBusChannelClient& operator= (const CFrameBusChannelClient&) = delete;

    /**
     * @brief Connect to the channel socket path, send the channel
     *        request and map the ring. All-zero profile fields ask for
     *        the native ring.
     * @return false on connect/refuse/map errors; resultError() carries
     *         the manager's negative result code when it refused.
     */
    bool connect (const std::string& socket_path,
                  uint32_t req_width = 0, uint32_t req_height = 0,
                  uint32_t req_format = 0, uint32_t req_fps = 0,
                  const std::string& who = "de_ir_camera");

    void close ();

    bool connected () const { return m_map != nullptr; }

    /** true once the manager closed the socket (route change, ring
     *  swap, producer exit) or the gone sentinel was seen. */
    bool producerGone () const { return m_producer_gone; }

    /** close() then connect() on the remembered path and request. */
    bool reconnect ();

    /**
     * @brief Block until the ring commits a frame newer than lastSeq(),
     *        then return it under the seqlock. On Linux the wait is a
     *        futex sleep on the low word of ring.write_seq - the
     *        producer's commit wake lands at once, there is no poll.
     * @param timeout_us bounded wait; short slices keep callers
     *        responsive to their own stop flags.
     * @return false on timeout, on producer exit (producerGone() is
     *         true then), or when not connected.
     */
    bool waitNext (FrameBusChannelView& out, uint64_t timeout_us);

    /** @brief seqlock check-after-use, same as CFrameBusClient::stillValid. */
    bool stillValid (const FrameBusChannelView& view) const;

    uint64_t lastSeq () const { return m_last_seq; }

    // served profile + camera id from the reply (valid while connected)
    uint32_t    servedWidth  () const { return m_served_width; }
    uint32_t    servedHeight () const { return m_served_height; }
    uint32_t    servedFormat () const { return m_served_format; }
    uint32_t    servedFps    () const { return m_served_fps; }
    std::string servedCamId  () const { return m_cam_id; }
    int32_t     resultError  () const { return m_result; }

    /**
     * @brief true once when the cam_id of a new connection differs
     *        from the cam_id of the connection it replaced - the
     *        manager moved the route to another camera. The first
     *        connect is never a change. Reconnects onto the same
     *        cam_id (worker restart) are not a change.
     */
    bool consumeRouteChanged ()
    {
        const bool changed = m_route_changed;
        m_route_changed = false;
        return changed;
    }

    /** @brief drop the cam_id memory so the next connect counts as the
     *         first - used when the caller re-opens the source. */
    void resetCameraId () { m_previous_cam_id.clear(); }

private:
    bool readFull  (void* buffer, size_t len);
    bool writeFull (const void* buffer, size_t len);
    int  recvFd    ();
    bool mapRing   (const channel_wire::FrameBusChannelReply& reply);
    bool latest    (FrameBusChannelView& out);

private:
    std::string m_socket_path;
    std::string m_who;
    uint32_t    m_req_width  = 0;
    uint32_t    m_req_height = 0;
    uint32_t    m_req_format = 0;
    uint32_t    m_req_fps    = 0;

    int      m_sock          = -1;
    int      m_shm_fd        = -1;
    uint8_t* m_map           = nullptr;
    size_t   m_map_bytes     = 0;
    bool     m_producer_gone = false;
    uint64_t m_last_seq      = 0;
    int32_t  m_result        = 0;
    bool     m_route_changed = false;

    uint32_t    m_served_width  = 0;
    uint32_t    m_served_height = 0;
    uint32_t    m_served_format = 0;
    uint32_t    m_served_fps    = 0;
    std::string m_cam_id;
    std::string m_previous_cam_id;
};


namespace channel_detail
{

/** seqlock retries before a read gives up on a hot slot (same budget as
 *  de::framebus::CFrameBusClient). */
constexpr int kTornRetries = 4;

} // namespace channel_detail


inline bool CFrameBusChannelClient::connect (const std::string& socket_path,
                                             uint32_t req_width, uint32_t req_height,
                                             uint32_t req_format, uint32_t req_fps,
                                             const std::string& who)
{
    close();
    m_socket_path = socket_path;
    m_who         = who;
    m_req_width   = req_width;
    m_req_height  = req_height;
    m_req_format  = req_format;
    m_req_fps     = req_fps;

    m_sock = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (m_sock < 0) return false;

    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    if (socket_path.size() >= sizeof(addr.sun_path))
    {
        close();
        return false;
    }
    std::strncpy(addr.sun_path, socket_path.c_str(), sizeof(addr.sun_path) - 1);

    if (::connect(m_sock, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0)
    {
        close();
        return false;
    }

    channel_wire::FrameBusChannelRequest request {};
    request.magic   = channel_wire::kMagicChannelRequest;
    request.version = channel_wire::kProtoVersion;
    request.width   = req_width;
    request.height  = req_height;
    request.format  = req_format;
    request.fps     = req_fps;
    std::strncpy(request.who, who.c_str(), sizeof(request.who) - 1);
    if (!writeFull(&request, sizeof(request)))
    {
        close();
        return false;
    }

    channel_wire::FrameBusChannelReply reply {};
    if (!readFull(&reply, sizeof(reply)))
    {
        close();
        return false;
    }
    m_result = reply.result;
    if (reply.result < 0)
    {
        // refused (no route, busy, bad profile) - the manager closes
        // its side right after the reply. close() clears m_result, so
        // re-store it for resultError() callers.
        close();
        m_result = reply.result;
        return false;
    }

    const de::framebus::FrameBusHello& hello = reply.hello;
    if (hello.magic != de::framebus::kMagic
        || hello.version != de::framebus::kVersion
        || hello.slot_count == 0
        || hello.slot_bytes < sizeof(de::framebus::FrameBusSlotHeader)
        || hello.shm_bytes < sizeof(de::framebus::FrameBusRingHeader)
        || (hello.shm_bytes - sizeof(de::framebus::FrameBusRingHeader)) / hello.slot_count
            < hello.slot_bytes)
    {
        close();
        return false;
    }

    m_shm_fd = recvFd();
    if (m_shm_fd < 0)
    {
        close();
        return false;
    }

    struct stat st {};
    if (::fstat(m_shm_fd, &st) != 0
        || static_cast<uint64_t>(st.st_size) < hello.shm_bytes)
    {
        close();
        return false;
    }

    void* map = ::mmap(nullptr, hello.shm_bytes, PROT_READ, MAP_SHARED, m_shm_fd, 0);
    if (map == MAP_FAILED)
    {
        m_map = nullptr;
        close();
        return false;
    }
    m_map       = static_cast<uint8_t*>(map);
    m_map_bytes = hello.shm_bytes;

    const auto* ring = reinterpret_cast<const de::framebus::FrameBusRingHeader*>(m_map);
    if (ring->magic != de::framebus::kMagic || ring->version != de::framebus::kVersion
        || ring->slot_count == 0 || ring->slot_count != hello.slot_count
        || ring->slot_bytes != hello.slot_bytes
        || de::framebus::slotOffset(*ring, ring->slot_count - 1) + ring->slot_bytes
            > m_map_bytes)
    {
        close();
        return false;
    }

    m_served_width  = reply.width;
    m_served_height = reply.height;
    m_served_format = reply.format;
    m_served_fps    = reply.fps;
    char cam_id[sizeof(reply.cam_id) + 1] {};
    std::memcpy(cam_id, reply.cam_id, sizeof(reply.cam_id));
    m_cam_id = cam_id;

    // the manager moved this channel to a different camera - state held
    // for the old feed is meaningless on the new one
    if (!m_previous_cam_id.empty() && m_previous_cam_id != m_cam_id)
    {
        m_route_changed = true;
    }
    m_previous_cam_id = m_cam_id;
    return true;
}

inline void CFrameBusChannelClient::close ()
{
    if (m_map != nullptr)
    {
        ::munmap(m_map, m_map_bytes);
        m_map = nullptr;
        m_map_bytes = 0;
    }
    if (m_shm_fd >= 0) { ::close(m_shm_fd); m_shm_fd = -1; }
    if (m_sock   >= 0) { ::close(m_sock);   m_sock   = -1; }
    m_producer_gone = false;
    m_last_seq      = 0;
    m_result        = 0;
    m_cam_id.clear();
}

inline bool CFrameBusChannelClient::reconnect ()
{
    const std::string path = m_socket_path;
    if (path.empty()) return false;
    return connect(path, m_req_width, m_req_height, m_req_format, m_req_fps, m_who);
}

inline bool CFrameBusChannelClient::readFull (void* buffer, size_t len)
{
    uint8_t* dst = static_cast<uint8_t*>(buffer);
    size_t done = 0;
    while (done < len)
    {
        const ssize_t n = ::recv(m_sock, dst + done, len - done, 0);
        if (n <= 0) return false;
        done += static_cast<size_t>(n);
    }
    return true;
}

inline bool CFrameBusChannelClient::writeFull (const void* buffer, size_t len)
{
    const uint8_t* src = static_cast<const uint8_t*>(buffer);
    size_t done = 0;
    while (done < len)
    {
        const ssize_t n = ::send(m_sock, src + done, len - done, MSG_NOSIGNAL);
        if (n <= 0) return false;
        done += static_cast<size_t>(n);
    }
    return true;
}

inline int CFrameBusChannelClient::recvFd ()
{
    // one payload byte accompanies the SCM_RIGHTS control message
    char data = 0;
    struct iovec iov { &data, 1 };
    char control[CMSG_SPACE(sizeof(int))] {};

    struct msghdr msg {};
    msg.msg_iov        = &iov;
    msg.msg_iovlen     = 1;
    msg.msg_control    = control;
    msg.msg_controllen = sizeof(control);

    const ssize_t n = ::recvmsg(m_sock, &msg, 0);
    if (n <= 0)
    {
        if (n == 0) m_producer_gone = true;
        return -1;
    }

    for (struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr;
         cmsg = CMSG_NXTHDR(&msg, cmsg))
    {
        if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS)
        {
            int fd = -1;
            std::memcpy(&fd, CMSG_DATA(cmsg), sizeof(fd));
            return fd;
        }
    }
    return -1;
}

inline bool CFrameBusChannelClient::latest (FrameBusChannelView& out)
{
    out = FrameBusChannelView{};
    if (m_map == nullptr) return false;

    const auto* ring = reinterpret_cast<const de::framebus::FrameBusRingHeader*>(m_map);

    // the ring geometry must still fit inside the mapped memfd
    if (ring->magic != de::framebus::kMagic || ring->version != de::framebus::kVersion
        || ring->slot_count == 0
        || ring->slot_bytes < sizeof(de::framebus::FrameBusSlotHeader)
        || de::framebus::slotOffset(*ring, ring->slot_count - 1) + ring->slot_bytes
            > m_map_bytes)
        return false;

    for (int attempt = 0; attempt < channel_detail::kTornRetries; ++attempt)
    {
        const uint64_t write_seq =
            ring->write_seq.load(std::memory_order_acquire);
        if (write_seq == 0) return false;   // no frame written yet
        if (write_seq == de::framebus::kSeqProducerGone)
        {
            m_producer_gone = true;
            return false;
        }

        const uint32_t index = static_cast<uint32_t>(write_seq % ring->slot_count);
        const auto* slot = reinterpret_cast<const de::framebus::FrameBusSlotHeader*>(
            m_map + de::framebus::slotOffset(*ring, index));

        const uint64_t seq_end_before =
            __atomic_load_n(&slot->seq_end, __ATOMIC_ACQUIRE);
        const uint64_t seq = slot->seq;
        FrameBusChannelView view;
        view.header      = slot;
        view.payload     = reinterpret_cast<const uint8_t*>(slot)
                         + sizeof(de::framebus::FrameBusSlotHeader);
        view.payload_len = slot->payload_len;
        view.seq         = seq;
        view.tm_capture  = slot->tm_capture;

        // seqlock: a changed value, a 0, or seq_end != seq means the
        // slot is mid-write (torn) - take the newer one
        const uint64_t seq_end_after =
            __atomic_load_n(&slot->seq_end, __ATOMIC_ACQUIRE);
        view.torn = (seq_end_before != seq_end_after)
                 || (seq_end_after == 0)
                 || (seq_end_after != seq)
                 || (view.payload_len > ring->slot_bytes - sizeof(de::framebus::FrameBusSlotHeader));

        if (view.torn)
        {
            out.torn = true;
            continue;
        }

        m_last_seq = seq;
        out = view;
        return true;
    }
    return false;
}

inline bool CFrameBusChannelClient::waitNext (FrameBusChannelView& out, uint64_t timeout_us)
{
    out = FrameBusChannelView{};
    if (m_map == nullptr) return false;

    const auto* ring = reinterpret_cast<const de::framebus::FrameBusRingHeader*>(m_map);
    const uint64_t deadline = de::clock::wallNowUsec() + timeout_us;

    for (;;)
    {
        // a killed producer leaves no sentinel - the socket EOF is the
        // fallback death signal (the socket carries nothing after the
        // handshake, so a cheap peek detects the close)
        if (m_sock >= 0)
        {
            char peek;
            const ssize_t n = ::recv(m_sock, &peek, 1,
                                     MSG_PEEK | MSG_DONTWAIT);
            if (n == 0) m_producer_gone = true;
        }
        if (m_producer_gone) return false;

        const uint64_t write_seq =
            ring->write_seq.load(std::memory_order_acquire);
        if (write_seq == de::framebus::kSeqProducerGone)
        {
            m_producer_gone = true;
            return false;
        }
        if (write_seq != 0 && write_seq != m_last_seq)
        {
            // a committed frame newer than the last read one exists
            if (latest(out)) return true;
            // torn past the retry budget - wait for the next commit
        }

        const uint64_t now = de::clock::wallNowUsec();
        if (now >= deadline) return false;

#if defined(__linux__)
        const uint64_t remaining = deadline - now;
        const struct timespec ts
        {
            static_cast<time_t>(remaining / 1000000ull),
            static_cast<long>((remaining % 1000000ull) * 1000ull)
        };
        // sleep while write_seq still equals the value just read; a
        // commit between the load and this call returns EAGAIN at once
        de::framebus::futexWaitWriteSeq(ring, write_seq, &ts);
#else
        const uint64_t left = deadline - now;
        de::clock::sleepWallUsec(left < 1000ull ? left : 1000ull);
#endif
    }
}

inline bool CFrameBusChannelClient::stillValid (const FrameBusChannelView& view) const
{
    if (view.header == nullptr) return false;
    return __atomic_load_n(&view.header->seq_end, __ATOMIC_ACQUIRE) == view.seq;
}

} // namespace ir_camera
} // namespace de

#endif
