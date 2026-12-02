#include <stdio.h>
#include <string.h>
#include <iostream>
#include <fstream>       
#include <iostream>      // For input/output operations (e.g., std::cout, std::cerr)
#include <filesystem>    // For directory iteration and path manipulation (C++17+)
#include <algorithm>     // For std::remove_if (used for trimming whitespace)
#include <stdexcept>     // For std::runtime_error
#include <vector>
#include <atomic>

#include <opencv2/imgproc.hpp>
 #include <fcntl.h>
 #include <unistd.h>
 #include <sys/ioctl.h>
 #include <linux/videodev2.h>
 #include <errno.h>


#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"

#include "video.hpp"

using namespace de::ir_camera;

namespace fs = std::filesystem; // Use a shorter alias for std::filesystem



/**
 * @brief Queries the current resolution of a V4L2 video device.
 *
 * This function attempts to open the specified video device and use the
 * VIDIOC_G_FMT ioctl to retrieve its current width and height.
 *
 * @param video_device_path The path to the V4L2 video device (e.g., "/dev/video0").
 * @param width Reference to an unsigned int to store the retrieved width.
 * @param height Reference to an unsigned int to store the retrieved height.
 * @return true if the resolution was successfully retrieved, false otherwise.
 */
bool CVideo::getVideoResolution (const std::string& video_device_path, unsigned int& width, unsigned int& height)
{
    // Initialize output parameters
    width = 0;
    height = 0;

    // Check if the path looks like a V4L2 device
    if (video_device_path.rfind("/dev/video", 0) != 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ << " does not appear to be a V4L2 device path (does not start with /dev/video)." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    int fd = open(video_device_path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Error: Failed to open V4L2 device " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ <<  ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; // We are querying a capture device

    if (CVideo::xioctl(fd, VIDIOC_G_FMT, &fmt) == 0) {
        width = fmt.fmt.pix.width;
        height = fmt.fmt.pix.height;
        std::cout << _SUCCESS_CONSOLE_TEXT_ << "Queried V4L2 device " << _LOG_CONSOLE_BOLD_TEXT << video_device_path
                  << _SUCCESS_CONSOLE_TEXT_ << " Resolution: " << _LOG_CONSOLE_BOLD_TEXT << width 
                  << _INFO_CONSOLE_TEXT << "x" << _LOG_CONSOLE_BOLD_TEXT << height << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(fd);
        return true;
    } else {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Error: Failed to get format for V4L2 device " << video_device_path << ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(fd);
        return false;
    }   
}

bool CVideo::getMaxSupportedResolution(const std::string& video_device_path, unsigned int& max_width, unsigned int& max_height)
{
    max_width = 0;
    max_height = 0;

    if (video_device_path.rfind("/dev/video", 0) != 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ << " is not a V4L2 device path." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    int fd = open(video_device_path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Error: Failed to open V4L2 device " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ <<  ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    struct v4l2_fmtdesc fmtdesc = {};
    fmtdesc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    for (fmtdesc.index = 0; xioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc) == 0; ++fmtdesc.index)
    {
        struct v4l2_frmsizeenum frmsize = {};
        frmsize.pixel_format = fmtdesc.pixelformat;
        for (frmsize.index = 0; xioctl(fd, VIDIOC_ENUM_FRAMESIZES, &frmsize) == 0; ++frmsize.index)
        {
            if (frmsize.type == V4L2_FRMSIZE_TYPE_DISCRETE)
            {
                max_width = std::max(max_width, frmsize.discrete.width);
                max_height = std::max(max_height, frmsize.discrete.height);
            }
            else if (frmsize.type == V4L2_FRMSIZE_TYPE_STEPWISE || frmsize.type == V4L2_FRMSIZE_TYPE_CONTINUOUS)
            {
                max_width = std::max(max_width, frmsize.stepwise.max_width);
                max_height = std::max(max_height, frmsize.stepwise.max_height);
            }
        }
    }

    close(fd);

    if (max_width == 0 || max_height == 0)
    {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Warning: Could not enumerate max resolution for " << video_device_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_TEXT_ << "Max supported resolution for " << _LOG_CONSOLE_BOLD_TEXT << video_device_path
              << _SUCCESS_CONSOLE_TEXT_ << ": " << _LOG_CONSOLE_BOLD_TEXT << max_width << _INFO_CONSOLE_TEXT << "x" << _LOG_CONSOLE_BOLD_TEXT << max_height
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}



// Function to trim leading and trailing whitespace from a string
std::string CVideo::trim(const std::string& str) {
    size_t first = str.find_first_not_of(" \t\n\r\f\v");
    if (std::string::npos == first) {
        return str; // No non-whitespace characters
    }
    size_t last = str.find_last_not_of(" \t\n\r\f\v");
    return str.substr(first, (last - first + 1));
}

/**
 * @brief Finds the index of a video device given its name.
 *
 * This function iterates through /sys/devices/virtual/video4linux/ directories,
 * reads the 'name' or 'card' file within each, and compares it to the
 * provided target device name.
 *
 * In the Video4Linux API, when multiple nodes exist for a single camera, the primary capture device is almost always the one with the lowest device index (e.g., video0). The higher-numbered node (e.g., video6) is often for metadata or a secondary, non-video-capture function
 *
 * @param targetDeviceName The name of the video device to search for.
 * @return The integer index of the device (e.g., 0 for /dev/video0),
 * or -1 if the device is not found.
 */
int CVideo::findVideoDeviceIndex(const std::string& targetDeviceName) {
    std::cout << _LOG_CONSOLE_BOLD_TEXT << ".... Searching for video device: " << _INFO_CONSOLE_BOLD_TEXT << targetDeviceName << _NORMAL_CONSOLE_TEXT_ << std::endl;

    const std::string prefix = "video";
    std::vector<int> matchingDeviceNumbers;

    try {
        for (const auto& entry : fs::directory_iterator("/dev")) {
            const std::string filename = entry.path().filename().string();

            // Match /dev/videoX pattern
            if (filename.rfind(prefix, 0) == 0 && filename.size() > prefix.size()) {
                // ... (Device number extraction remains the same)
                std::string numStr = filename.substr(prefix.size());
                if (std::all_of(numStr.begin(), numStr.end(), [](unsigned char c){ return std::isdigit(c); })) {
                    int deviceNumber = std::stoi(numStr);
                    fs::path deviceDir = "/sys/class/video4linux/" + filename;

                    if (!fs::exists(deviceDir)) continue;

                    std::string currentCardLabel;
                    // ... (Logic to read 'name' or 'card' remains the same)
                    fs::path nameFilePath = deviceDir / "name";
                    std::ifstream nameFile(nameFilePath);
                    if (nameFile.is_open()) {
                        std::getline(nameFile, currentCardLabel);
                        nameFile.close();
                    } else {
                        fs::path cardFilePath = deviceDir / "card";
                        std::ifstream cardFile(cardFilePath);
                        if (cardFile.is_open()) {
                            std::getline(cardFile, currentCardLabel);
                            cardFile.close();
                        }
                    }
                    
                    if (trim(currentCardLabel) == trim(targetDeviceName)) {
                        matchingDeviceNumbers.push_back(deviceNumber);
                    }
                }
            }
        }
    } catch (const fs::filesystem_error& e) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Filesystem error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return -1;
    }

    // After iterating through all devices, select the lowest index
    if (!matchingDeviceNumbers.empty()) {
        int lowestIndex = *std::min_element(matchingDeviceNumbers.begin(), matchingDeviceNumbers.end());
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << ".... Found primary device: " << _INFO_CONSOLE_BOLD_TEXT << "/dev/video" << lowestIndex << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return lowestIndex;
    }

    std::cout << "Device '" << targetDeviceName << "' not found." << std::endl;
    return -1;
}

/**
 * How long read() waits for a fresh slot before reporting a failure,
 * reconnect backoff included. The caller counts a timeout like an
 * empty V4L2 read, so a producer that is down for a while is absorbed
 * by the caller's own frame cadence.
 */
static constexpr uint64_t FRAME_BUS_READ_TIMEOUT_US = 500000;

/**
 * de_capture channel socket (group B) -> BGR frames. The connect runs
 * the FrameBusChannelRequest handshake, asks for the configured profile
 * when present, and falls back to the native ring when the worker cannot
 * serve that profile.
 */
bool CFrameBusChannelCapture::open (const std::string& socket_path,
                                    int desired_width, int desired_height)
{
    m_socket_path    = socket_path;
    m_desired_width  = desired_width;
    m_desired_height = desired_height;
    m_native_request = false;
    m_last_seq = 0;
    m_size_logged = false;
    m_channel_client.resetCameraId();

    if (socket_path.empty())
    {
        return false;
    }

    return tryConnect();
}

bool CFrameBusChannelCapture::tryConnect ()
{
    const uint32_t request_width = m_native_request || m_desired_width <= 0
        ? 0 : (uint32_t) m_desired_width;
    const uint32_t request_height = m_native_request || m_desired_height <= 0
        ? 0 : (uint32_t) m_desired_height;

    if (m_channel_client.connect(m_socket_path, request_width, request_height, 0, 0, "de_ir_camera"))
    {
        return true;
    }

    // A profile the worker cannot serve is refused with
    // kResultNoRing/kResultTimeout; the native ring always exists -
    // fall back once and stay on it.
    if (!m_native_request && (request_width != 0 || request_height != 0)
        && m_channel_client.resultError() <= -4)
    {
        m_native_request = true;
        return m_channel_client.connect(m_socket_path, 0, 0, 0, 0, "de_ir_camera");
    }
    return false;
}

void CFrameBusChannelCapture::close ()
{
    m_channel_client.close();
}

bool CFrameBusChannelCapture::isOpen () const
{
    return m_channel_client.connected();
}

bool CFrameBusChannelCapture::read (cv::Mat& frame)
{
    const uint64_t deadline_us = get_time_usec_monotonic() + FRAME_BUS_READ_TIMEOUT_US;

    for (;;)
    {
        if (!m_channel_client.connected())
        {
            if (!tryConnect())
            {
                if (get_time_usec_monotonic() >= deadline_us)
                {
                    return false;
                }
                wait_time_nsec(0, 100000000);   // 100 ms reconnect backoff
                continue;
            }
            m_last_seq = 0;
            std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "frame bus connected: " << _INFO_CONSOLE_TEXT
                      << m_socket_path
                      << " cam_id:" << _LOG_CONSOLE_BOLD_TEXT << m_channel_client.servedCamId()
                      << _INFO_CONSOLE_TEXT << " "
                      << m_channel_client.servedWidth() << "x" << m_channel_client.servedHeight()
                      << " format:" << m_channel_client.servedFormat()
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }

        const uint64_t now_us = get_time_usec_monotonic();
        if (now_us >= deadline_us)
        {
            return false;
        }

        // waitNext() sleeps on the ring write sequence. A manager close
        // is seen as socket EOF; reconnect then picks the replacement ring.
        FrameBusChannelView view;
        if (!m_channel_client.waitNext(view, deadline_us - now_us))
        {
            if (m_channel_client.producerGone())
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "frame bus channel closed - reconnecting"
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
                m_channel_client.close();
                continue;
            }
            return false;
        }

        if (view.seq == m_last_seq || view.payload_len == 0)
        {
            continue;
        }
        m_last_seq = view.seq;
        ++m_frames_received;

        frame = channelViewToBgr(view);
        if (frame.empty())
        {
            continue;   // torn slot - take the next commit
        }

        if (!m_size_logged)
        {
            m_size_logged = true;
            if (m_expected_width > 0 && m_expected_height > 0
                && (frame.cols != m_expected_width || frame.rows != m_expected_height))
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WARNING:" << _INFO_CONSOLE_TEXT
                          << " frame bus delivers " << _ERROR_CONSOLE_TEXT_
                          << frame.cols << "x" << frame.rows
                          << _INFO_CONSOLE_TEXT << " not the configured "
                          << _ERROR_CONSOLE_TEXT_ << m_expected_width << "x" << m_expected_height
                          << _INFO_CONSOLE_TEXT << " - check the de_capture channel profile"
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }

        if (m_frames_received == 1 || (m_frames_received % 60) == 0)
        {
            std::cout << _INFO_CONSOLE_TEXT << "frame bus frames: " << _LOG_CONSOLE_BOLD_TEXT
                      << m_frames_received << _INFO_CONSOLE_TEXT
                      << " latest " << _LOG_CONSOLE_BOLD_TEXT
                      << frame.cols << "x" << frame.rows << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }

        return true;
    }
}

/**
 * Ring-slot payload -> BGR frame for the fusion pipeline.
 * The payload is copied out of shared memory first. The slot seqlock
 * (seq_end vs seq) is read after the copy. A mismatch means the
 * producer rewrote the slot during the copy: the frame is dropped
 * (empty Mat).
 */
static cv::Mat slotPayloadToBgr (
    const volatile de::framebus::FrameBusSlotHeader* header,
    const uint8_t* payload, size_t payload_len, uint64_t seq)
{
    if (header == nullptr || payload == nullptr)
    {
        return cv::Mat();
    }

    // Read the header fields once; the producer may rewrite them.
    const int      width  = static_cast<int>(header->width);
    const int      height = static_cast<int>(header->height);
    const int      stride = static_cast<int>(header->stride);
    const uint32_t format = header->format;
    if (width <= 0 || height <= 0 || stride < width)
    {
        return cv::Mat();
    }

    size_t needed = 0;
    int    rows   = height;
    int    type   = CV_8UC1;
    int    code   = 0;
    switch (format)
    {
        case de::framebus::FRAME_FORMAT_NV21:
            rows = height + height / 2; code = cv::COLOR_YUV2BGR_NV21; break;
        case de::framebus::FRAME_FORMAT_YV12:
            rows = height + height / 2; code = cv::COLOR_YUV2BGR_YV12; break;
        case de::framebus::FRAME_FORMAT_GRAY8:
            code = cv::COLOR_GRAY2BGR; break;
        case de::framebus::FRAME_FORMAT_RGBA8888:
            type = CV_8UC4; code = cv::COLOR_RGBA2BGR; break;
        case de::framebus::FRAME_FORMAT_I420:
            rows = height + height / 2; code = cv::COLOR_YUV2BGR_I420; break;
        default:
            return cv::Mat();
    }
    needed = static_cast<size_t>(stride) * rows;
    if (payload_len < needed)
    {
        return cv::Mat();
    }

    // 1) copy out of shared memory
    std::vector<uint8_t> copy(needed);
    memcpy(copy.data(), payload, needed);

    // 2) seqlock check after the copy: changed = torn, drop the frame
    std::atomic_thread_fence(std::memory_order_acquire);
    if (header->seq_end != seq || header->seq != seq)
    {
        return cv::Mat();
    }

    // 3) convert from the private copy
    cv::Mat bgr;
    if (type == CV_8UC4)
    {
        const cv::Mat rgba(rows, stride / 4, CV_8UC4, copy.data());
        cv::cvtColor(rgba, bgr, code);
        // crop each row to width when stride is wider than width
        const int stride_pixels = stride / 4;
        if (stride_pixels < width)
        {
            return cv::Mat();
        }
        return stride_pixels == width ? bgr : bgr(cv::Rect(0, 0, width, height)).clone();
    }

    const cv::Mat src(rows, stride, CV_8UC1, copy.data());
    cv::cvtColor(src, bgr, code);
    return stride == width
           ? bgr
           : bgr(cv::Rect(0, 0, width, height)).clone();
}

cv::Mat CFrameBusChannelCapture::channelViewToBgr (const FrameBusChannelView& view)
{
    return slotPayloadToBgr(view.header, view.payload,
                            view.payload_len, view.seq);
}
