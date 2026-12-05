#ifndef VIDEO_H
#define VIDEO_H

// Headers for V4L2
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>

#include <string>

#include <opencv2/core.hpp>

#include "framebus_channel.hpp"

namespace de
{
namespace ir_camera
{

class CVideo
{

    public:
    
        /**
         * @brief Wrapper for the ioctl system call that handles interrupted system calls.
         *
         * This function repeatedly calls ioctl until it either succeeds or fails for a reason
         * other than being interrupted by a signal (EINTR). This is useful for ensuring that
         * transient interruptions do not cause the operation to fail.
         *
         * @param fh      File handle on which to perform the ioctl operation.
         * @param request Device-dependent request code.
         * @param arg     Pointer to memory containing arguments for the ioctl request.
         * @return        Result of the ioctl call. Returns -1 on error, otherwise returns the result of ioctl.
         */
        static inline int xioctl(int fh, unsigned long request, void *arg) {
            int r;
            do {
                r = ioctl(fh, request, arg);
            } while (-1 == r && EINTR == errno);
            return r;
        }

        static bool getVideoResolution(const std::string& video_device_path, unsigned int& width, unsigned int& height);
        static bool getMaxSupportedResolution(const std::string& video_device_path, unsigned int& max_width, unsigned int& max_height);

        static int findVideoDeviceIndex(const std::string& targetDeviceName);

    private:

        static std::string trim(const std::string& str);
};

/**
 * @brief de_capture channel-socket RGB source. camera.source=framebus
 *        names a de_capture channel; the manager routes that channel to
 *        a camera and may close the socket when the route or worker is
 *        replaced. read() reconnects and returns the newest frame as
 *        BGR, so the fusion pipeline sees the same cv::Mat shape as the
 *        cv::VideoCapture path.
 */
class CFrameBusChannelCapture
{
    public:

        /**
         * @brief Remember the channel socket and request profile, then
         *        try the first connect. A failed connect is not fatal -
         *        de_capture and its routes come up in any order, so
         *        read() keeps retrying.
         */
        bool open (const std::string& socket_path,
                   int desired_width, int desired_height);

        void close ();

        /** @brief true while the channel socket is connected and the
         *         ring is mapped. */
        bool isOpen () const;

        inline void setExpectedSize (const int width, const int height)
        {
            m_expected_width = width;
            m_expected_height = height;
        }

        /**
         * @brief Copy the newest ring slot into frame as BGR, waiting up
         *        to the internal timeout for a fresh sequence. Reconnects
         *        when the manager closed the socket.
         * @return false on timeout - the caller treats it like an empty
         *         V4L2 read.
         */
        bool read (cv::Mat& frame);

        uint32_t servedWidth () const { return m_channel_client.servedWidth(); }
        uint32_t servedHeight () const { return m_channel_client.servedHeight(); }

    private:

        bool tryConnect ();
        static cv::Mat channelViewToBgr (const FrameBusChannelView& view);

    private:
        CFrameBusChannelClient m_channel_client;
        std::string m_socket_path;
        int m_desired_width = 0;
        int m_desired_height = 0;
        bool m_native_request = false;
        uint64_t m_last_seq = 0;
        uint64_t m_frames_received = 0;
        int m_expected_width = 0;
        int m_expected_height = 0;
        bool m_size_logged = false;
};

}
}

#endif
