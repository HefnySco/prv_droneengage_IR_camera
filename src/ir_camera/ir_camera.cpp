#include <algorithm>
#include <chrono>
#include <errno.h>
#include <opencv2/core/ocl.hpp>
#include <opencv2/opencv.hpp>
#include <sys/mman.h>
#include <thread>
#include <mutex>
#include <atomic>
#include <iostream>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "ir_camera.hpp"
#include "framebus_server.hpp"
#include "video.hpp"

#include "../de_common/de_databus/messages.hpp"
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>


using namespace de::ir_camera;

// Global state for thermal frame handling
std::mutex g_frame_mutex;
cv::Mat g_thermal_frame;
std::vector<float> g_thermal_temperatures;
uint16_t g_thermal_rows = 0;
uint16_t g_thermal_cols = 0;
std::atomic<bool> g_frame_ready{false};
uint64_t g_thermal_seq = 0;

bool CIRCamera::init(const std::string& thermal_port,
                      const std::string& output_video_device,
                      uint16_t frames_to_skip_between_messages,
                      const std::string& source_video_device,
                      bool dual_camera_enabled,
                      int display_mode,
                      bool display_enabled,
                      bool de_camera_draw,
                      bool rgb_source_is_frame_bus,
                      int rgb_desired_width,
                      int rgb_desired_height) {
    
    // Load configuration for temporal averaging
    de::CConfigFile& config = de::CConfigFile::getInstance();
    Json_de jsonConfig = config.GetConfigJSON();
    
    if (jsonConfig.contains("hotspot") && jsonConfig["hotspot"].is_object()) {
        const auto& h = jsonConfig["hotspot"];
        m_hotspot_config.min_delta_c  = h.value("min_delta_c", m_hotspot_config.min_delta_c);
        m_hotspot_config.min_temp_c   = h.value("min_temp_c", m_hotspot_config.min_temp_c);
        m_hotspot_config.min_area_px  = h.value("min_area_px", m_hotspot_config.min_area_px);
        m_hotspot_config.max_spots    = h.value("max_spots", m_hotspot_config.max_spots);
        m_hotspot_config.cold_enabled = h.value("coldspot_enabled", m_hotspot_config.cold_enabled);
    }
    if (jsonConfig.contains("thermal_reconnect") && jsonConfig["thermal_reconnect"].is_object()) {
        const auto& reconnect = jsonConfig["thermal_reconnect"];
        m_thermal_reconnect_config.stall_timeout_ms = reconnect.value("stall_timeout_ms", m_thermal_reconnect_config.stall_timeout_ms);
        m_thermal_reconnect_config.backoff_min_ms = reconnect.value("backoff_min_ms", m_thermal_reconnect_config.backoff_min_ms);
        m_thermal_reconnect_config.backoff_max_ms = reconnect.value("backoff_max_ms", m_thermal_reconnect_config.backoff_max_ms);
    }
    m_thermal_reconnect_config.stall_timeout_ms = std::max<uint32_t>(1, m_thermal_reconnect_config.stall_timeout_ms);
    m_thermal_reconnect_config.backoff_min_ms = std::max<uint32_t>(1, m_thermal_reconnect_config.backoff_min_ms);
    m_thermal_reconnect_config.backoff_max_ms = std::max<uint32_t>(m_thermal_reconnect_config.backoff_min_ms,
                                                                    m_thermal_reconnect_config.backoff_max_ms);
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "thermal_reconnect: stall_timeout_ms="
              << _INFO_CONSOLE_BOLD_TEXT << m_thermal_reconnect_config.stall_timeout_ms
              << _LOG_CONSOLE_BOLD_TEXT << " backoff_min_ms="
              << _INFO_CONSOLE_BOLD_TEXT << m_thermal_reconnect_config.backoff_min_ms
              << _LOG_CONSOLE_BOLD_TEXT << " backoff_max_ms="
              << _INFO_CONSOLE_BOLD_TEXT << m_thermal_reconnect_config.backoff_max_ms
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (jsonConfig.contains("framebus") && jsonConfig["framebus"].is_object()) {
        const auto& framebus = jsonConfig["framebus"];
        m_framebus_enabled = framebus.value("enabled", m_framebus_enabled);
        m_framebus_socket_dir = framebus.value("socket_dir", m_framebus_socket_dir);
        m_framebus_thermal_scale = framebus.value("thermal_scale", m_framebus_thermal_scale);
        m_framebus_slot_count = framebus.value("slot_count", m_framebus_slot_count);
    }
    m_framebus_thermal_scale = std::max<uint32_t>(1, m_framebus_thermal_scale);
    m_framebus_slot_count = std::max<uint32_t>(2, m_framebus_slot_count);
    if (m_framebus_enabled) {
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "framebus producer: socket_dir="
                  << _INFO_CONSOLE_BOLD_TEXT << m_framebus_socket_dir
                  << _LOG_CONSOLE_BOLD_TEXT << " thermal_scale="
                  << _INFO_CONSOLE_BOLD_TEXT << m_framebus_thermal_scale
                  << _LOG_CONSOLE_BOLD_TEXT << " slot_count="
                  << _INFO_CONSOLE_BOLD_TEXT << m_framebus_slot_count
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (jsonConfig.contains("cam_id") && jsonConfig["cam_id"].is_string() && !jsonConfig["cam_id"].get<std::string>().empty()) {
        m_cam_id = jsonConfig["cam_id"].get<std::string>();
    }
    // optional horizontal field of view (deg) for the perceive capability advert; 0 = unknown
    if (jsonConfig.contains("hfov") && jsonConfig["hfov"].is_number()) {
        m_hfov = jsonConfig["hfov"].get<double>();
    }
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "hotspot: min_delta_c=" << _INFO_CONSOLE_BOLD_TEXT << m_hotspot_config.min_delta_c
              << _LOG_CONSOLE_BOLD_TEXT << " min_temp_c=" << _INFO_CONSOLE_BOLD_TEXT << m_hotspot_config.min_temp_c
              << _LOG_CONSOLE_BOLD_TEXT << " min_area_px=" << _INFO_CONSOLE_BOLD_TEXT << m_hotspot_config.min_area_px
              << _LOG_CONSOLE_BOLD_TEXT << " max_spots=" << _INFO_CONSOLE_BOLD_TEXT << m_hotspot_config.max_spots
              << _LOG_CONSOLE_BOLD_TEXT << " cold=" << _INFO_CONSOLE_BOLD_TEXT << m_hotspot_config.cold_enabled
              << _LOG_CONSOLE_BOLD_TEXT << " cam_id=" << _INFO_CONSOLE_BOLD_TEXT << m_cam_id
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (jsonConfig.contains("advanced_tracking")) {
        const auto& advanced = jsonConfig["advanced_tracking"];
        m_temporal_averaging_enabled = advanced.value("temporal_averaging_enabled", false);
        m_temporal_smooth_frames = advanced.value("temporal_smooth_frames", 3);
        
        // Initialize temporal filter with configured parameters
        if (m_temporal_averaging_enabled) {
            m_temporal_filter.setBufferSize(m_temporal_smooth_frames);
            std::cout << _LOG_CONSOLE_BOLD_TEXT << "Temporal averaging enabled with " 
                      << _INFO_CONSOLE_BOLD_TEXT << m_temporal_smooth_frames 
                      << _LOG_CONSOLE_BOLD_TEXT << " frames" 
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }
    
    // Enable OpenCV OpenCL acceleration if available
    cv::ocl::setUseOpenCL(true);

    m_frames_to_skip_between_messages = frames_to_skip_between_messages;
    m_process = false;
    m_thermal_port = thermal_port;
    m_dual_camera_enabled = dual_camera_enabled;
    m_display_mode = display_mode;
    m_display_enabled = display_enabled;
    m_de_camera_draw = de_camera_draw;
    m_rgb_source_is_frame_bus = rgb_source_is_frame_bus;
    m_rgb_desired_width = rgb_desired_width;
    m_rgb_desired_height = rgb_desired_height;
    m_source_video_device = source_video_device;

    // Initialize thermal camera
    if (!initThermalCamera(thermal_port)) {
        return false;
    }

    // Initialize RGB camera if dual camera mode is enabled
    if (m_dual_camera_enabled && !source_video_device.empty()) {
        if (!initRGBCamera(source_video_device)) {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                      << "WARNING: Failed to initialize RGB camera, disabling dual camera mode"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            m_dual_camera_enabled = false;
        } else {
            // Get RGB frame dimensions for V4L2 output. A frame-bus
            // source may not be connected yet; the configured profile is
            // the best size contract then, with 640x480 as the last default.
            if (m_rgb_source_is_frame_bus) {
                if (m_framebus_capture.isOpen()
                    && m_framebus_capture.servedWidth() > 0
                    && m_framebus_capture.servedHeight() > 0) {
                    m_rgb_width = static_cast<int>(m_framebus_capture.servedWidth());
                    m_rgb_height = static_cast<int>(m_framebus_capture.servedHeight());
                } else {
                    m_rgb_width = m_rgb_desired_width > 0 ? m_rgb_desired_width : 640;
                    m_rgb_height = m_rgb_desired_height > 0 ? m_rgb_desired_height : 480;
                }
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "RGB frame bus resolution: "
                          << _INFO_CONSOLE_BOLD_TEXT << m_rgb_width << "x" << m_rgb_height
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            } else if (m_rgb_capture.isOpened()) {
                m_rgb_width = static_cast<int>(m_rgb_capture.get(cv::CAP_PROP_FRAME_WIDTH));
                m_rgb_height = static_cast<int>(m_rgb_capture.get(cv::CAP_PROP_FRAME_HEIGHT));
                std::cout << _LOG_CONSOLE_BOLD_TEXT << "RGB camera resolution: "
                          << _INFO_CONSOLE_BOLD_TEXT << m_rgb_width << "x" << m_rgb_height
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
            }
        }
    }

    // Initialize V4L2 output device
    // output_video_device is already translated to full path in ir_camera_main.cpp
    // Note: This must be called AFTER RGB camera init to get correct dimensions
    if (!initTargetVirtualVideoDevice(output_video_device)) {
        if (m_thermal_source) {
            m_thermal_source->close();
            m_thermal_source.reset();
        }
        if (m_rgb_capture.isOpened()) {
            m_rgb_capture.release();
        }
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "IR Camera has been initialized."
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return true;
}

bool CIRCamera::initThermalCamera(const std::string& thermal_port) {
    // GL-0387: the temperature source comes from the factory by driver
    // name; camera.thermal_driver absent keeps the production default
    std::string driver_name = "mi48";
    {
        const Json_de jsonConfig = de::CConfigFile::getInstance().GetConfigJSON();
        if (jsonConfig.contains("camera") && jsonConfig["camera"].is_object()) {
            const auto& camera = jsonConfig["camera"];
            if (camera.contains("thermal_driver") && camera["thermal_driver"].is_string()) {
                driver_name = camera["thermal_driver"].get<std::string>();
            }
        }
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
              << "Thermal Camera Driver:" << _LOG_CONSOLE_BOLD_TEXT << driver_name
              << _LOG_CONSOLE_BOLD_TEXT << " Port:" << _LOG_CONSOLE_BOLD_TEXT << thermal_port
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    std::string driver_error;
    std::unique_ptr<CThermalSource> initial_source;
    if (!CThermalSourceFactory::create(driver_name, initial_source, driver_error)) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to create thermal source: "
                  << _INFO_CONSOLE_BOLD_TEXT << driver_error
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    // GL-0406: every driver sits behind the same reconnecting source.
    // A fresh driver instance is created for each retry, so a serial
    // driver does not have to survive its own failed open state.
    CThermalSourceCreator source_creator = [driver_name]() -> std::unique_ptr<CThermalSource> {
        std::unique_ptr<CThermalSource> source;
        std::string create_error;
        if (!CThermalSourceFactory::create(driver_name, source, create_error)) {
            return nullptr;
        }
        return source;
    };

    m_thermal_source = std::unique_ptr<CThermalSource>(
        new CThermalSourceSupervisor(std::move(initial_source),
                                     source_creator,
                                     m_thermal_reconnect_config));

    if (!m_thermal_source->open(thermal_port,
        [this](const std::vector<float>& temperatures, const uint16_t rows, const uint16_t cols) {
            this->onThermalFrame(temperatures, rows, cols);
        })) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to open thermal source: "
                  << _INFO_CONSOLE_BOLD_TEXT << driver_name
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_thermal_source.reset();
        return false;
    }

    return true;
}

bool CIRCamera::resolveOutputGeometry() {
    // Non-blocking: false until the first thermal frame lands. Callers
    // either wait in a loop (the v4l2 device setup, as before) or retry
    // on every processing pass (the frame-bus producer).
    if (!g_frame_ready) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(g_frame_mutex);
        m_thermal_width = g_thermal_frame.cols;
        m_thermal_height = g_thermal_frame.rows;
    }

    // Determine output dimensions based on mode
    if (m_dual_camera_enabled
        && (m_rgb_source_is_frame_bus || m_rgb_capture.isOpened())) {
        // Use RGB frame dimensions for dual camera mode
        m_image_width = m_rgb_width;
        m_image_height = m_rgb_height;
    } else {
        // Use IR camera dimensions for IR-only mode
        m_image_width = m_thermal_width;
        m_image_height = m_thermal_height;
    }

    // the I420 byte count belongs to the geometry, not to the v4l2
    // device: the fused frame-bus ring uses it too
    m_yuv_frame_size = m_image_width * m_image_height * 3 / 2;

    return true;
}

bool CIRCamera::initFrameBusProducer() {
    // "thermal" ring: the upright colour-mapped thermal image at the
    // sensor resolution scaled up. I420 asks for even dimensions.
    const uint32_t thermal_width = static_cast<uint32_t>(m_thermal_width * m_framebus_thermal_scale) & ~1u;
    const uint32_t thermal_height = static_cast<uint32_t>(m_thermal_height * m_framebus_thermal_scale) & ~1u;
    if (thermal_width == 0 || thermal_height == 0) return false;
    m_framebus_thermal_width = thermal_width;
    m_framebus_thermal_height = thermal_height;

    de::framebus::CFrameBusProducer::Config thermal_config;
    thermal_config.width = thermal_width;
    thermal_config.height = thermal_height;
    thermal_config.format = de::framebus::FRAME_FORMAT_I420;
    thermal_config.slot_count = m_framebus_slot_count;
    if (!m_framebus_thermal_ring.start(thermal_config)) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Frame bus: cannot start the thermal ring"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    // "fused" ring: the same image the v4l2loopback device gets
    de::framebus::CFrameBusProducer::Config fused_config;
    fused_config.width = static_cast<uint32_t>(m_image_width);
    fused_config.height = static_cast<uint32_t>(m_image_height);
    fused_config.format = de::framebus::FRAME_FORMAT_I420;
    fused_config.slot_count = m_framebus_slot_count;
    if (!m_framebus_fused_ring.start(fused_config)) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Frame bus: cannot start the fused ring"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_framebus_thermal_ring.stop();
        return false;
    }

    m_framebus_server = std::unique_ptr<CFrameBusChannelServer>(new CFrameBusChannelServer());
    if (!m_framebus_server->start(m_framebus_socket_dir)) {
        m_framebus_server.reset();
        m_framebus_thermal_ring.stop();
        m_framebus_fused_ring.stop();
        return false;
    }
    const bool thermal_ok = m_framebus_server->addChannel("thermal", &m_framebus_thermal_ring,
                                  thermal_width, thermal_height,
                                  de::framebus::FRAME_FORMAT_I420);
    const bool fused_ok = m_framebus_server->addChannel("fused", &m_framebus_fused_ring,
                                  static_cast<uint32_t>(m_image_width),
                                  static_cast<uint32_t>(m_image_height),
                                  de::framebus::FRAME_FORMAT_I420);
    if (!thermal_ok || !fused_ok) {
        // most likely a second instance with the same framebus socket_dir;
        // the running instance keeps its sockets
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Frame bus: cannot serve the channel sockets in "
                  << m_framebus_socket_dir << " - frame bus output disabled"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        stopFrameBusProducer();
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Frame bus producer serving "
              << _INFO_CONSOLE_BOLD_TEXT << m_framebus_socket_dir << "/thermal.sock"
              << _LOG_CONSOLE_BOLD_TEXT << " (" << thermal_width << "x" << thermal_height << ")"
              << _LOG_CONSOLE_BOLD_TEXT << " and " << _INFO_CONSOLE_BOLD_TEXT
              << m_framebus_socket_dir << "/fused.sock"
              << _LOG_CONSOLE_BOLD_TEXT << " (" << m_image_width << "x" << m_image_height << ")"
              << _LOG_CONSOLE_BOLD_TEXT << " I420"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}

void CIRCamera::stopFrameBusProducer() {
    if (m_framebus_server) {
        m_framebus_server->stop();
        m_framebus_server.reset();
    }
    // stop() publishes kSeqProducerGone so consumers see the end at once
    if (m_framebus_thermal_ring.running()) m_framebus_thermal_ring.stop();
    if (m_framebus_fused_ring.running()) m_framebus_fused_ring.stop();
}

void CIRCamera::publishThermalRingFrame(const cv::Mat& thermal_bgr) {
    if (!m_framebus_thermal_ring.running() || thermal_bgr.empty()) return;

    cv::Mat scaled;
    cv::resize(thermal_bgr, scaled,
               cv::Size(m_framebus_thermal_width, m_framebus_thermal_height),
               0, 0, cv::INTER_NEAREST);

    cv::Mat i420;
    cv::cvtColor(scaled, i420, cv::COLOR_BGR2YUV_I420);
    if (!i420.isContinuous()) return;

    m_framebus_thermal_ring.writeFrame(i420.data,
                                       static_cast<uint32_t>(i420.total() * i420.elemSize()),
                                       m_framebus_thermal_width,
                                       get_time_usec_monotonic());
}

void CIRCamera::publishFusedRingFrame(const uint8_t* i420_data, size_t i420_len) {
    if (!m_framebus_fused_ring.running() || i420_data == nullptr) return;

    m_framebus_fused_ring.writeFrame(i420_data, static_cast<uint32_t>(i420_len),
                                     static_cast<uint32_t>(m_image_width),
                                     get_time_usec_monotonic());
}

bool CIRCamera::initTargetVirtualVideoDevice(const std::string& output_video_device) {
    m_virtual_device_opened = false;

    if (output_video_device.empty()) {
        m_output_video_active = false;
        return true;
    }

    m_output_video_path = output_video_device;
    m_output_video_active = true;

    // Open the virtual video device
    m_video_fd = open(m_output_video_path.c_str(), O_RDWR | O_NONBLOCK);

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
              << "Video Output:" << _LOG_CONSOLE_BOLD_TEXT << m_output_video_path
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    if (m_video_fd < 0) {
        std::cout << "Error: Could not open virtual video device "
                  << m_output_video_path << ": " << strerror(errno) << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
              << "Successfully opened virtual video device: "
              << _LOG_CONSOLE_BOLD_TEXT << m_output_video_path
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    // Wait for the first frame so the dimensions are known
    int wait_count = 0;
    while (!g_frame_ready && wait_count < 50) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        wait_count++;
    }

    if (!resolveOutputGeometry()) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Timeout waiting for first thermal frame"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(m_video_fd);
        return false;
    }

    const int output_width = m_image_width;
    const int output_height = m_image_height;

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    fmt.fmt.pix.width = output_width;
    fmt.fmt.pix.height = output_height;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    fmt.fmt.pix.bytesperline = output_width;
    fmt.fmt.pix.sizeimage = (output_width * output_height * 3) / 2;

    if (CVideo::xioctl(m_video_fd, VIDIOC_S_FMT, &fmt) < 0) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to set video format on "
                  << _INFO_CONSOLE_BOLD_TEXT << m_output_video_path << " "
                  << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(m_video_fd);
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Successfully set format for "
              << m_output_video_path << ":" << _INFO_CONSOLE_BOLD_TEXT
              << fmt.fmt.pix.width << _LOG_CONSOLE_BOLD_TEXT << "x"
              << _INFO_CONSOLE_BOLD_TEXT << fmt.fmt.pix.height
              << _LOG_CONSOLE_BOLD_TEXT << " pixformat YUV420"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    m_virtual_device_opened = true;
    return true;
}

void CIRCamera::destroyVirtualVideoDevice() {
    if (m_video_fd != -1) {
        close(m_video_fd);
        m_video_fd = -1;
        std::cout << "Virtual video device closed." << std::endl;
    }
    m_virtual_device_opened = false;
}

bool CIRCamera::uninit() {
    std::cout << _INFO_CONSOLE_TEXT << "Starting IR camera uninitialization..." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
    // Stop processing first
    stop();

    // Stop the thermal source (stops the stream, joins its thread,
    // releases the device)
    if (m_thermal_source) {
        std::cout << _INFO_CONSOLE_TEXT << "Stopping thermal streaming..." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_thermal_source->close();
        m_thermal_source.reset();
    }
    
    // Release the RGB source if opened
    if (m_rgb_source_is_frame_bus) {
        m_framebus_capture.close();
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "RGB frame bus released"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    } else if (m_rgb_capture.isOpened()) {
        m_rgb_capture.release();
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "RGB camera released"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    // Close and cleanup virtual output device
    if (m_virtual_device_opened || m_video_fd != -1) {
        destroyVirtualVideoDevice();
    }

    // GL-0408: after the processing thread is joined, so no write
    // touches a stopped ring. stop() publishes kSeqProducerGone.
    stopFrameBusProducer();
    
    std::cout << _SUCCESS_CONSOLE_TEXT_ << "IR camera uninitialization complete" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}

void CIRCamera::pause() {
    if (m_callback_camera != nullptr) {
        m_callback_camera->onIRStatusChanged(TrackingTarget_STATUS_TRACKING_STOPPED);
    }
}

void CIRCamera::stop() {
    clearCameraOverlayShapes();

    const bool was_processing = m_process;
    m_process = false;

    if (was_processing && m_callback_camera != nullptr) {
        m_callback_camera->onIRStatusChanged(TrackingTarget_STATUS_TRACKING_STOPPED);
    }

    // the thread may have exited by itself (m_process cleared on error) or not
    // yet set m_process: it is still joinable, and must be joined either way.
    if (m_framesThread.joinable())
        m_framesThread.join();
}

void CIRCamera::setCameraDraw(const bool de_camera_draw) {
    if (!de_camera_draw) {
        clearCameraOverlayShapes();
    }
    m_de_camera_draw = de_camera_draw;
}

void CIRCamera::clearCameraOverlayShapes() {
    if (m_overlay_shapes_drawn && m_callback_camera != nullptr) {
        m_callback_camera->onCameraOverlayRemove();
        m_overlay_shapes_drawn = false;
    }
}

void CIRCamera::start() {
    // GL-0387: a source may not need a port (the sim feed driver), so
    // the guard is the created source, not the port string
    if (!m_thermal_source) {
        return;
    }

    // never assign over a joinable thread (std::terminate)
    if (m_framesThread.joinable()) {
        m_process = false;
        m_framesThread.join();
    }

    m_process = true;
    m_framesThread = std::thread([this]() { this->processIRFrames(); });
}

void CIRCamera::onThermalFrame(const std::vector<float>& temperatures, 
                                const uint16_t rows, 
                                const uint16_t cols) {
    if (temperatures.empty()) {
        return;
    }

    std::lock_guard<std::mutex> lock(g_frame_mutex);
    g_thermal_rows = rows;
    g_thermal_cols = cols;
    g_thermal_temperatures = temperatures;
    ++g_thermal_seq;

    // Create a matrix from temperature data
    cv::Mat frame(rows, cols, CV_32F);
    for (uint16_t c = 0; c < cols; ++c) {
        for (uint16_t r = 0; r < rows; ++r) {
            frame.at<float>(r, c) = temperatures[c * rows + r];
        }
    }

    // Normalize temperatures to 0-255 range for display
    double min_temp, max_temp;
    cv::minMaxLoc(frame, &min_temp, &max_temp);
    cv::Mat frame_normalized;
    frame.convertTo(frame_normalized, CV_8U, 255.0 / (max_temp - min_temp), 
                    -min_temp * 255.0 / (max_temp - min_temp));

    // Invert and apply colormap
    cv::applyColorMap(frame_normalized, g_thermal_frame, cv::COLORMAP_JET);

    // Rotate 90 degrees clockwise
    cv::rotate(g_thermal_frame, g_thermal_frame, cv::ROTATE_90_CLOCKWISE);

    // Update thermal dimensions after rotation (cols and rows are swapped)
    m_thermal_width = g_thermal_frame.cols;
    m_thermal_height = g_thermal_frame.rows;

    g_frame_ready = true;
}

bool CIRCamera::latestTemperatures(cv::Mat& temps, uint64_t& seq) {
    std::lock_guard<std::mutex> lock(g_frame_mutex);
    if (g_thermal_temperatures.empty() || g_thermal_rows == 0 || g_thermal_cols == 0) {
        return false;
    }

    temps = cv::Mat(g_thermal_rows, g_thermal_cols, CV_32F);
    for (uint16_t c = 0; c < g_thermal_cols; ++c) {
        for (uint16_t r = 0; r < g_thermal_rows; ++r) {
            temps.at<float>(r, c) = g_thermal_temperatures[c * g_thermal_rows + r];
        }
    }
    seq = g_thermal_seq;
    return true;
}

void CIRCamera::findHotColdPoints(const cv::Mat& thermal_frame,
                                   cv::Point& hot_point,
                                   cv::Point& cold_point,
                                   float& max_temp,
                                   float& min_temp) {
    if (thermal_frame.empty()) {
        return;
    }

    std::vector<float> temperatures;
    uint16_t rows, cols;
    
    {
        std::lock_guard<std::mutex> lock(g_frame_mutex);
        temperatures = g_thermal_temperatures;
        rows = g_thermal_rows;
        cols = g_thermal_cols;
    }
    
    if (temperatures.empty()) {
        return;
    }

    // Create a matrix from temperature data (same as in onThermalFrame)
    cv::Mat frame(rows, cols, CV_32F);
    for (uint16_t c = 0; c < cols; ++c) {
        for (uint16_t r = 0; r < rows; ++r) {
            frame.at<float>(r, c) = temperatures[c * rows + r];
        }
    }

    // Find min and max locations on the original unrotated frame
    cv::Point min_loc, max_loc;
    double min_val, max_val;
    cv::minMaxLoc(frame, &min_val, &max_val, &min_loc, &max_loc);
    
    min_temp = static_cast<float>(min_val);
    max_temp = static_cast<float>(max_val);
    
    // Transform coordinates for 90-degree clockwise rotation
    // Following advanced_display.cpp logic: new_x = (rows - 1 - old_y), new_y = old_x
    cold_point.x = rows - 1 - min_loc.y;
    cold_point.y = min_loc.x;
    hot_point.x = rows - 1 - max_loc.y;
    hot_point.y = max_loc.x;
}

cv::Mat CIRCamera::thermalToColorMap(const std::vector<float>& temperatures,
                                      uint16_t rows, uint16_t cols) {
    cv::Mat frame(rows, cols, CV_32F);
    for (uint16_t c = 0; c < cols; ++c) {
        for (uint16_t r = 0; r < rows; ++r) {
            frame.at<float>(r, c) = temperatures[c * rows + r];
        }
    }

    double min_temp, max_temp;
    cv::minMaxLoc(frame, &min_temp, &max_temp);
    cv::Mat frame_normalized;
    frame.convertTo(frame_normalized, CV_8U, 255.0 / (max_temp - min_temp),
                    -min_temp * 255.0 / (max_temp - min_temp));

    cv::Mat frame_inverted = 255 - frame_normalized;
    cv::Mat colored;
    cv::applyColorMap(frame_inverted, colored, cv::COLORMAP_JET);
    cv::rotate(colored, colored, cv::ROTATE_90_CLOCKWISE);

    return colored;
}

void CIRCamera::processIRFrames() {
    cv::Mat yuv_frame;

    const std::chrono::milliseconds target_frame_time_ms(1000 / m_target_fps);

    // m_process is set true by start() before the thread is spawned, so a stop()
    // issued right after start() is not overwritten by the thread.
    uint64_t frame_counter = 0;

    if (m_callback_camera) {
        m_callback_camera->onIRStatusChanged(TrackingTarget_STATUS_TRACKING_DETECTED);
    }

    std::string window_name = "IR Camera";
    if (m_display_enabled) {
        cv::namedWindow(window_name, cv::WINDOW_AUTOSIZE);
    }

    while (m_process) {
        auto start_time = std::chrono::high_resolution_clock::now();

        cv::Mat thermal_frame;
        cv::Mat rgb_frame;
        cv::Mat output_frame;
        cv::Point hot_point, cold_point;
        float max_temp = 0.0f, min_temp = 0.0f;

        // Capture RGB frame if dual camera enabled
        if (m_dual_camera_enabled) {
            if (m_rgb_source_is_frame_bus) {
                if (!m_framebus_capture.read(rgb_frame)) {
                    rgb_frame.release();
                }
            } else if (m_rgb_capture.isOpened()) {
                m_rgb_capture >> rgb_frame;
            }
        }

        // The frame-bus ring can fall back to the native profile when the
        // requested profile is absent. Keep the fusion geometry fixed to
        // the size the output device was opened with.
        if (m_rgb_source_is_frame_bus && !rgb_frame.empty()
            && m_rgb_width > 0 && m_rgb_height > 0
            && (rgb_frame.cols != m_rgb_width || rgb_frame.rows != m_rgb_height)) {
            cv::resize(rgb_frame, rgb_frame, cv::Size(m_rgb_width, m_rgb_height),
                       0, 0, cv::INTER_LINEAR);
        }

        // Get thermal frame
        {
            std::lock_guard<std::mutex> lock(g_frame_mutex);
            if (!g_thermal_frame.empty()) {
                thermal_frame = g_thermal_frame.clone();
            }
        }

        if (thermal_frame.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        // GL-0408: the rings start lazily once the first frame fixes
        // the geometry. Late start keeps init() non-blocking for
        // sources that deliver their first frame only after startup.
        if (m_framebus_enabled && !m_framebus_server) {
            if (resolveOutputGeometry() && !initFrameBusProducer()) {
                std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
                          << "Frame bus producer failed to start - continuing without it"
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
                m_framebus_enabled = false;  // do not retry every pass
            }
        }

        // Apply temporal averaging to visual frame if enabled
        cv::Mat display_frame = thermal_frame;
        if (m_temporal_averaging_enabled) {
            // Convert to float for averaging
            cv::Mat thermal_float;
            thermal_frame.convertTo(thermal_float, CV_32F);
            
            // Apply temporal filter
            cv::Mat averaged_float = m_temporal_filter(thermal_float);
            
            // Convert back to original format
            averaged_float.convertTo(display_frame, thermal_frame.type());
        }

        // GL-0408: publish the plain thermal image (averaged when
        // enabled, upright, colour-mapped) before any marker drawing
        publishThermalRingFrame(display_frame);

        // Find hot and cold points on thermal frame
        findHotColdPoints(thermal_frame, hot_point, cold_point, max_temp, min_temp);

        // + marker size/thickness in thermal pixels
        const int marker_size = 5;
        const int marker_thickness = 2;

        // Draw + markers on display frame (averaged or original)
        if (m_de_camera_draw) {
            // The '+' markers are drawn by de_camera's overlay library on the
            // streamed frame instead of painting them on the thermal frame.
            // Sent on the messaging cadence; positions are normalized against
            // the output frame (display-mode aware).
            const bool should_skip_overlay = (frame_counter % m_frames_to_skip_between_messages) != 0;
            if (!should_skip_overlay && m_callback_camera) {
                const bool rgb_active = m_dual_camera_enabled && !rgb_frame.empty();
                const cv::Point2f hot_out = mapThermalToOutputPoint(hot_point, rgb_active);
                const cv::Point2f cold_out = mapThermalToOutputPoint(cold_point, rgb_active);
                const float marker_arm = cv::norm(mapThermalToOutputPoint(hot_point + cv::Point(0, marker_size), rgb_active) - hot_out);
                m_callback_camera->onCameraOverlayHotCold(
                    hot_out.x, hot_out.y,
                    cold_out.x, cold_out.y,
                    marker_arm);
                m_overlay_shapes_drawn = true;
            }
        } else {
            // Red + for hot point
            cv::line(display_frame,
                     cv::Point(hot_point.x - marker_size, hot_point.y),
                     cv::Point(hot_point.x + marker_size, hot_point.y),
                     cv::Scalar(0, 0, 255), marker_thickness);
            cv::line(display_frame,
                     cv::Point(hot_point.x, hot_point.y - marker_size),
                     cv::Point(hot_point.x, hot_point.y + marker_size),
                     cv::Scalar(0, 0, 255), marker_thickness);

            // Blue + for cold point
            cv::line(display_frame,
                     cv::Point(cold_point.x - marker_size, cold_point.y),
                     cv::Point(cold_point.x + marker_size, cold_point.y),
                     cv::Scalar(255, 0, 0), marker_thickness);
            cv::line(display_frame,
                     cv::Point(cold_point.x, cold_point.y - marker_size),
                     cv::Point(cold_point.x, cold_point.y + marker_size),
                     cv::Scalar(255, 0, 0), marker_thickness);
        }

        // Combine frames based on display mode
        if (m_dual_camera_enabled && !rgb_frame.empty()) {
            switch (m_display_mode) {
                case 2: // Side-by-side
                    output_frame = sideBySide(rgb_frame, display_frame);
                    break;
                case 3: // Overlay
                    output_frame = overlayThermalOnRGB(rgb_frame, display_frame);
                    break;
                case 4: // Picture-in-Picture
                    output_frame = pictureInPicture(rgb_frame, display_frame);
                    break;
                default: // Thermal only
                    output_frame = display_frame;
                    break;
            }
        } else {
            output_frame = display_frame;
        }

        // Fusion diagnostics belong to the final fused output in every display mode.
        drawFusionOverlays(output_frame);

        // One observation frame per NEW thermal frame (hotspots/coldspots as obs, 6546)
        if (m_callback_camera) {
            cv::Mat temps;
            uint64_t seq = 0;
            if (latestTemperatures(temps, seq) && seq != m_last_observed_seq) {
                m_last_observed_seq = seq;
                m_callback_camera->onObservations(
                    de::ir_camera::detectHotspots(temps, m_hotspot_config, m_cam_id, get_time_usec_monotonic()));
            }
        }

        // Stream to V4L2 device and the fused frame-bus ring. One
        // I420 conversion feeds both sinks; each stays optional.
        const bool fused_ring_active = m_framebus_fused_ring.running();
        if ((m_virtual_device_opened || fused_ring_active) && !output_frame.empty()) {
            cv::cvtColor(output_frame, yuv_frame, cv::COLOR_BGR2YUV_I420);

            if (yuv_frame.isContinuous() &&
                yuv_frame.total() * yuv_frame.elemSize() == m_yuv_frame_size) {
                publishFusedRingFrame(yuv_frame.data, m_yuv_frame_size);
            }

            if (m_virtual_device_opened &&
                yuv_frame.isContinuous() &&
                yuv_frame.total() * yuv_frame.elemSize() == m_yuv_frame_size) {
                ssize_t bytes_written = write(m_video_fd, yuv_frame.data, m_yuv_frame_size);
                if (bytes_written < 0) {
                    std::cout << "Error: Failed to write frame to " << m_output_video_path
                              << ": " << strerror(errno) << " (errno: " << errno << ")"
                              << std::endl;

                    if (errno == EAGAIN || errno == EWOULDBLOCK) {
                        std::cerr << "Warning: Virtual device " << m_output_video_path
                                  << " buffer full? Try reading from it." << std::endl;
                    }
                }
            } else if (m_virtual_device_opened) {
                std::cerr << "Fatal Error: YUV frame is not continuous or has unexpected size ("
                          << yuv_frame.total() * yuv_frame.elemSize() << " vs "
                          << m_yuv_frame_size
                          << "). Cannot write to V4L2 device." << std::endl;
            }
        }

        // Display window if enabled
        if (m_display_enabled && !output_frame.empty()) {
            cv::imshow(window_name, output_frame);
            int key = cv::waitKey(1) & 0xFF;
            std::lock_guard<std::mutex> calib_lock(m_calib_mutex);
            
            const double scale_step = 0.02;
            const int offset_step = 2;
            const double rotation_step = 0.5;
            
            if (key == 'q' || key == 27) {
                std::cout << "Quit requested from display window" << std::endl;
                m_process = false;
            }
            else if (key == '1') {
                m_display_mode = 2;
                std::cout << "Mode: Side-by-side" << std::endl;
            }
            else if (key == '2') {
                m_display_mode = 3;
                std::cout << "Mode: Overlay" << std::endl;
            }
            else if (key == '3') {
                m_display_mode = 4;
                std::cout << "Mode: Picture-in-Picture" << std::endl;
            }
            else if (key == '+' || key == '=') {
                m_calib_params.alpha = std::min(1.0, m_calib_params.alpha + 0.1);
                std::cout << "Alpha: " << m_calib_params.alpha << std::endl;
            }
            else if (key == '-') {
                m_calib_params.alpha = std::max(0.0, m_calib_params.alpha - 0.1);
                std::cout << "Alpha: " << m_calib_params.alpha << std::endl;
            }
            else if (key == 'w') {
                m_calib_params.scale_y += scale_step;
                std::cout << "Scale Y: " << m_calib_params.scale_y << std::endl;
            }
            else if (key == 's') {
                m_calib_params.scale_y = std::max(0.1, m_calib_params.scale_y - scale_step);
                std::cout << "Scale Y: " << m_calib_params.scale_y << std::endl;
            }
            else if (key == 'd') {
                m_calib_params.scale_x += scale_step;
                std::cout << "Scale X: " << m_calib_params.scale_x << std::endl;
            }
            else if (key == 'a') {
                m_calib_params.scale_x = std::max(0.1, m_calib_params.scale_x - scale_step);
                std::cout << "Scale X: " << m_calib_params.scale_x << std::endl;
            }
            else if (key == 82) { // Up arrow
                m_calib_params.offset_y -= offset_step;
                std::cout << "Offset Y: " << m_calib_params.offset_y << std::endl;
            }
            else if (key == 84) { // Down arrow
                m_calib_params.offset_y += offset_step;
                std::cout << "Offset Y: " << m_calib_params.offset_y << std::endl;
            }
            else if (key == 81) { // Left arrow
                m_calib_params.offset_x -= offset_step;
                std::cout << "Offset X: " << m_calib_params.offset_x << std::endl;
            }
            else if (key == 83) { // Right arrow
                m_calib_params.offset_x += offset_step;
                std::cout << "Offset X: " << m_calib_params.offset_x << std::endl;
            }
            else if (key == 'z') {
                m_calib_params.rotation -= rotation_step;
                std::cout << "Rotation: " << m_calib_params.rotation << " deg" << std::endl;
            }
            else if (key == 'x') {
                m_calib_params.rotation += rotation_step;
                std::cout << "Rotation: " << m_calib_params.rotation << " deg" << std::endl;
            }
            else if (key == 'p') {
                saveCalibrationToConfig();
                std::cout << "Calibration saved to config file" << std::endl;
            }
            else if (key == 'r') {
                m_calib_params = CalibrationParams();
                std::cout << "Reset transformation" << std::endl;
            }
        }

        auto end_time = std::chrono::high_resolution_clock::now();
        auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time);

        if (elapsed_time < target_frame_time_ms) {
            auto sleep_for = (target_frame_time_ms - elapsed_time);
            std::this_thread::sleep_for(sleep_for);
        }

        ++frame_counter;
    }

    std::cout << _LOG_CONSOLE_BOLD_TEXT << "IR camera stopped" << _NORMAL_CONSOLE_TEXT_
              << std::endl;

    if (m_display_enabled) {
        cv::destroyAllWindows();
    }
}

float CIRCamera::revScaleX(const float& x) const {
    return (x / m_thermal_width);
}

float CIRCamera::revScaleY(const float& y) const {
    return (y / m_thermal_height);
}

cv::Point2f CIRCamera::mapThermalToOutputPoint(const cv::Point2f& point, const bool rgb_active) const {
    cv::Point2f out(0.0f, 0.0f);

    if (!rgb_active || m_rgb_width <= 0 || m_rgb_height <= 0) {
        // thermal-only output: the output frame IS the thermal frame
        out.x = point.x / m_thermal_width;
        out.y = point.y / m_thermal_height;
    } else {
        switch (m_display_mode) {
        case 2: {
            // side-by-side: thermal resized to RGB height and appended right
            // (mirrors sideBySide())
            const double scale = static_cast<double>(m_rgb_height) / m_thermal_height;
            const int thermal_out_width = (static_cast<int>(m_thermal_width * scale) + 1) & ~1;
            const int total_width = m_rgb_width + thermal_out_width;
            out.x = (m_rgb_width + point.x * scale) / total_width;
            out.y = (point.y * scale) / m_rgb_height;
            break;
        }
        case 3: {
            // overlay: thermal resized to RGB dims then warped by the
            // calibration affine (mirrors overlayThermalOnRGB()/stretchImage())
            const cv::Point2f rgb_point(point.x * m_rgb_width / m_thermal_width,
                                        point.y * m_rgb_height / m_thermal_height);
            const cv::Point2f center(m_rgb_width / 2.0f, m_rgb_height / 2.0f);
            const CalibrationParams calibration = getCalibrationParams();
            cv::Mat rot_matrix = cv::getRotationMatrix2D(center, calibration.rotation, 1.0);
            rot_matrix.at<double>(0, 0) *= calibration.scale_x;
            rot_matrix.at<double>(0, 1) *= calibration.scale_x;
            rot_matrix.at<double>(1, 0) *= calibration.scale_y;
            rot_matrix.at<double>(1, 1) *= calibration.scale_y;
            rot_matrix.at<double>(0, 2) += calibration.offset_x;
            rot_matrix.at<double>(1, 2) += calibration.offset_y;
            out.x = (rot_matrix.at<double>(0, 0) * rgb_point.x +
                     rot_matrix.at<double>(0, 1) * rgb_point.y +
                     rot_matrix.at<double>(0, 2)) / m_rgb_width;
            out.y = (rot_matrix.at<double>(1, 0) * rgb_point.x +
                     rot_matrix.at<double>(1, 1) * rgb_point.y +
                     rot_matrix.at<double>(1, 2)) / m_rgb_height;
            break;
        }
        case 4: {
            // picture-in-picture: thermal shrunk into the bottom-right corner
            // (mirrors pictureInPicture() default pip_scale=0.3, margin=10)
            const int pip_width  = static_cast<int>(m_rgb_width * 0.3);
            const int pip_height = static_cast<int>(m_rgb_height * 0.3);
            const int pip_x = m_rgb_width - pip_width - 10;
            const int pip_y = m_rgb_height - pip_height - 10;
            out.x = (pip_x + (point.x / m_thermal_width) * pip_width) / m_rgb_width;
            out.y = (pip_y + (point.y / m_thermal_height) * pip_height) / m_rgb_height;
            break;
        }
        default:
            // mode 1 (separate) or anything else outputs the thermal frame
            out.x = point.x / m_thermal_width;
            out.y = point.y / m_thermal_height;
            break;
        }
    }

    out.x = std::min(1.0f, std::max(0.0f, out.x));
    out.y = std::min(1.0f, std::max(0.0f, out.y));
    return out;
}

// Dual camera helper methods implementation
bool CIRCamera::initRGBCamera(const std::string& source_video_device) {
    if (m_rgb_source_is_frame_bus) {
        m_framebus_capture.setExpectedSize(m_rgb_desired_width, m_rgb_desired_height);
        const bool connected = m_framebus_capture.open(
            source_video_device, m_rgb_desired_width, m_rgb_desired_height);
        if (!connected) {
            std::cout << _LOG_CONSOLE_BOLD_TEXT
                      << "RGB frame bus not reachable yet - capture loop will retry: "
                      << _INFO_CONSOLE_BOLD_TEXT << source_video_device
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return true;
        }

        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                  << "RGB frame bus opened: " << _LOG_CONSOLE_BOLD_TEXT << source_video_device
                  << _INFO_CONSOLE_TEXT << " "
                  << m_framebus_capture.servedWidth() << "x" << m_framebus_capture.servedHeight()
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return true;
    }

    m_rgb_capture.open(source_video_device);
    if (!m_rgb_capture.isOpened()) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                  << "Failed to open RGB camera: " << source_video_device
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }
    
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
              << "RGB camera opened: " << _LOG_CONSOLE_BOLD_TEXT << source_video_device
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}

void CIRCamera::setCalibrationParams(const CalibrationParams& params) {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    auto clamp_params = [](CalibrationParams& value) {
        value.scale_x = std::max(0.1, std::min(5.0, value.scale_x));
        value.scale_y = std::max(0.1, std::min(5.0, value.scale_y));
        value.rotation = std::max(-180.0, std::min(180.0, value.rotation));
        value.alpha = std::max(0.0, std::min(1.0, value.alpha));
    };
    m_calib_params = params;
    clamp_params(m_calib_params);
    if (m_saved_calib_params.scale_x == 1.0 && m_saved_calib_params.scale_y == 1.0
        && m_saved_calib_params.offset_x == 0 && m_saved_calib_params.offset_y == 0
        && m_saved_calib_params.rotation == 0.0 && m_saved_calib_params.alpha == 0.5) {
        m_saved_calib_params = m_calib_params;
    }
}

CIRCamera::CalibrationParams CIRCamera::getCalibrationParams() const {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    return m_calib_params;
}

void CIRCamera::setFusionDisplayMode(int mode) {
    if (mode < 2 || mode > 4) return;
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    m_display_mode = mode;
}

void CIRCamera::setFusionOverlayOptions(bool grid, bool edge) {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    m_fusion_grid = grid;
    m_fusion_edge = edge;
}

bool CIRCamera::applyFusionSet(const nlohmann::json& params, std::string& err) {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    const double frame_width = m_rgb_width > 0 ? m_rgb_width : (m_thermal_width > 0 ? m_thermal_width : 640);
    const double frame_height = m_rgb_height > 0 ? m_rgb_height : (m_thermal_height > 0 ? m_thermal_height : 480);
    auto number = [&params](const char* name, bool& present) -> double {
        present = params.contains(name) && params[name].is_number();
        return present ? params[name].get<double>() : 0.0;
    };
    bool present = false;
    double value = number("sx", present);
    if (present) m_calib_params.scale_x = std::max(0.1, std::min(5.0, value));
    value = number("sy", present);
    if (present) m_calib_params.scale_y = std::max(0.1, std::min(5.0, value));
    value = number("ox", present);
    if (present) m_calib_params.offset_x = static_cast<int>(std::lround(std::max(-1.0, std::min(1.0, value)) * frame_width));
    value = number("oy", present);
    if (present) m_calib_params.offset_y = static_cast<int>(std::lround(std::max(-1.0, std::min(1.0, value)) * frame_height));
    value = number("rot", present);
    if (present) m_calib_params.rotation = std::max(-180.0, std::min(180.0, value));
    value = number("al", present);
    if (present) m_calib_params.alpha = std::max(0.0, std::min(1.0, value));
    value = number("mode", present);
    if (present) {
        const int mode = static_cast<int>(value);
        if (mode < 2 || mode > 4) {
            err = "mode must be 2, 3 or 4";
            return false;
        }
        m_display_mode = mode;
    }
    if (params.contains("grid") && params["grid"].is_boolean()) m_fusion_grid = params["grid"].get<bool>();
    if (params.contains("edge") && params["edge"].is_boolean()) m_fusion_edge = params["edge"].get<bool>();
    return true;
}

nlohmann::json CIRCamera::fusionState() const {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    const double frame_width = m_rgb_width > 0 ? m_rgb_width : (m_thermal_width > 0 ? m_thermal_width : 640);
    const double frame_height = m_rgb_height > 0 ? m_rgb_height : (m_thermal_height > 0 ? m_thermal_height : 480);
    const bool dirty =
        m_calib_params.scale_x != m_saved_calib_params.scale_x ||
        m_calib_params.scale_y != m_saved_calib_params.scale_y ||
        m_calib_params.offset_x != m_saved_calib_params.offset_x ||
        m_calib_params.offset_y != m_saved_calib_params.offset_y ||
        m_calib_params.rotation != m_saved_calib_params.rotation ||
        m_calib_params.alpha != m_saved_calib_params.alpha;
    return nlohmann::json{
        {"sx", m_calib_params.scale_x},
        {"sy", m_calib_params.scale_y},
        {"ox", frame_width != 0 ? m_calib_params.offset_x / frame_width : 0.0},
        {"oy", frame_height != 0 ? m_calib_params.offset_y / frame_height : 0.0},
        {"rot", m_calib_params.rotation},
        {"al", m_calib_params.alpha},
        {"mode", m_display_mode.load()},
        {"edge", m_fusion_edge},
        {"grid", m_fusion_grid},
        {"dirty", dirty}
    };
}

bool CIRCamera::loadCalibrationFile() {
    std::ifstream input(m_calibration_file);
    if (!input.good()) return false;
    nlohmann::json data;
    try {
        input >> data;
    } catch (...) {
        return false;
    }
    CalibrationParams params = getCalibrationParams();
    if (data.contains("sx") && data["sx"].is_number()) params.scale_x = data["sx"].get<double>();
    if (data.contains("sy") && data["sy"].is_number()) params.scale_y = data["sy"].get<double>();
    if (data.contains("px") && data["px"].is_number()) params.offset_x = data["px"].get<int>();
    else if (data.contains("ox") && data["ox"].is_number()) {
        const double width = m_rgb_width > 0 ? m_rgb_width : 640;
        params.offset_x = static_cast<int>(std::lround(data["ox"].get<double>() * width));
    }
    if (data.contains("py") && data["py"].is_number()) params.offset_y = data["py"].get<int>();
    else if (data.contains("oy") && data["oy"].is_number()) {
        const double height = m_rgb_height > 0 ? m_rgb_height : 480;
        params.offset_y = static_cast<int>(std::lround(data["oy"].get<double>() * height));
    }
    if (data.contains("rot") && data["rot"].is_number()) params.rotation = data["rot"].get<double>();
    if (data.contains("al") && data["al"].is_number()) params.alpha = data["al"].get<double>();
    setCalibrationParams(params);
    {
        std::lock_guard<std::mutex> lock(m_calib_mutex);
        m_saved_calib_params = m_calib_params;
        if (data.contains("mode") && data["mode"].is_number_integer()) {
            const int mode = data["mode"].get<int>();
            if (mode >= 2 && mode <= 4) m_display_mode = mode;
        }
        if (data.contains("edge") && data["edge"].is_boolean()) m_fusion_edge = data["edge"].get<bool>();
        if (data.contains("grid") && data["grid"].is_boolean()) m_fusion_grid = data["grid"].get<bool>();
    }
    return true;
}

void CIRCamera::saveCalibrationToConfig() {
    // This function intentionally does not rewrite the module config. The
    // calibration lives in its own JSON file so the commented config stays unchanged.
    const double frame_width = m_rgb_width > 0 ? m_rgb_width : 640;
    const double frame_height = m_rgb_height > 0 ? m_rgb_height : 480;
    nlohmann::json data = {
        {"sx", m_calib_params.scale_x},
        {"sy", m_calib_params.scale_y},
        {"ox", frame_width != 0 ? m_calib_params.offset_x / frame_width : 0.0},
        {"oy", frame_height != 0 ? m_calib_params.offset_y / frame_height : 0.0},
        {"px", m_calib_params.offset_x},
        {"py", m_calib_params.offset_y},
        {"rot", m_calib_params.rotation},
        {"al", m_calib_params.alpha},
        {"mode", m_display_mode.load()},
        {"edge", m_fusion_edge},
        {"grid", m_fusion_grid}
    };
    std::ofstream output(m_calibration_file);
    output << data.dump(4) << std::endl;
}

bool CIRCamera::saveCalibration() {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    saveCalibrationToConfig();
    m_saved_calib_params = m_calib_params;
    return true;
}

bool CIRCamera::revertCalibration() {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    m_calib_params = m_saved_calib_params;
    return true;
}

void CIRCamera::resetCalibration() {
    std::lock_guard<std::mutex> lock(m_calib_mutex);
    m_calib_params = CalibrationParams();
}

void CIRCamera::drawFusionOverlays(cv::Mat& frame) const {
    bool grid = false;
    bool edge = false;
    {
        std::lock_guard<std::mutex> lock(m_calib_mutex);
        grid = m_fusion_grid;
        edge = m_fusion_edge;
    }
    if (frame.empty()) return;
    if (grid) {
        for (int x = frame.cols / 4; x < frame.cols; x += frame.cols / 4) {
            cv::line(frame, cv::Point(x, 0), cv::Point(x, frame.rows), cv::Scalar(80, 255, 80), 1);
        }
        for (int y = frame.rows / 4; y < frame.rows; y += frame.rows / 4) {
            cv::line(frame, cv::Point(0, y), cv::Point(frame.cols, y), cv::Scalar(80, 255, 80), 1);
        }
    }
    if (edge) {
        cv::Mat gray;
        cv::Mat edges;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        cv::Canny(gray, edges, 60, 140);
        cv::Mat edge_bgr;
        cv::cvtColor(edges, edge_bgr, cv::COLOR_GRAY2BGR);
        cv::addWeighted(frame, 1.0, edge_bgr, 0.35, 0.0, frame);
    }
}

cv::Mat CIRCamera::stretchImage(const cv::Mat& image, double scale_x, double scale_y, 
                                  int offset_x, int offset_y, double rotation) {
    int h = image.rows;
    int w = image.cols;
    cv::Point2f center(w / 2.0f, h / 2.0f);
    
    cv::Mat rot_matrix = cv::getRotationMatrix2D(center, rotation, 1.0);
    rot_matrix.at<double>(0, 0) *= scale_x;
    rot_matrix.at<double>(0, 1) *= scale_x;
    rot_matrix.at<double>(1, 0) *= scale_y;
    rot_matrix.at<double>(1, 1) *= scale_y;
    rot_matrix.at<double>(0, 2) += offset_x;
    rot_matrix.at<double>(1, 2) += offset_y;
    
    cv::Mat result;
    cv::warpAffine(image, result, rot_matrix, cv::Size(w, h),
                   cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
    return result;
}

cv::Mat CIRCamera::overlayThermalOnRGB(const cv::Mat& rgb_image, const cv::Mat& thermal_image) {
    const CalibrationParams calibration = getCalibrationParams();
    cv::Mat thermal_resized;
    cv::resize(thermal_image, thermal_resized, rgb_image.size(), 0, 0, cv::INTER_LINEAR);
    
    cv::Mat thermal_stretched = stretchImage(thermal_resized, 
        calibration.scale_x, calibration.scale_y,
        calibration.offset_x, calibration.offset_y, 
        calibration.rotation);
    
    cv::Mat result;
    cv::addWeighted(rgb_image, 1.0 - calibration.alpha, 
                    thermal_stretched, calibration.alpha, 0, result);
    return result;
}

cv::Mat CIRCamera::sideBySide(const cv::Mat& rgb_image, const cv::Mat& thermal_image) {
    cv::Mat thermal_resized;
    double scale = static_cast<double>(rgb_image.rows) / thermal_image.rows;
    
    // Calculate new dimensions and ensure they are even (required for YUV420)
    int new_width = static_cast<int>(thermal_image.cols * scale);
    int new_height = static_cast<int>(thermal_image.rows * scale);
    
    // Round to nearest even number
    new_width = (new_width + 1) & ~1;
    new_height = (new_height + 1) & ~1;
    
    cv::resize(thermal_image, thermal_resized, cv::Size(new_width, new_height), 0, 0, cv::INTER_LINEAR);
    
    // Ensure result width is also even
    cv::Mat result;
    cv::hconcat(rgb_image, thermal_resized, result);
    
    // If concatenated result has odd width, crop by 1 pixel
    if (result.cols % 2 != 0) {
        result = result(cv::Rect(0, 0, result.cols - 1, result.rows));
    }
    
    return result;
}

cv::Mat CIRCamera::pictureInPicture(const cv::Mat& rgb_image, const cv::Mat& thermal_image, double pip_scale) {
    cv::Mat result = rgb_image.clone();
    
    int pip_width = static_cast<int>(rgb_image.cols * pip_scale);
    int pip_height = static_cast<int>(rgb_image.rows * pip_scale);
    cv::Mat thermal_pip;
    cv::resize(thermal_image, thermal_pip, cv::Size(pip_width, pip_height), 0, 0, cv::INTER_LINEAR);
    
    int margin = 10;
    int x = rgb_image.cols - pip_width - margin;
    int y = rgb_image.rows - pip_height - margin;
    
    thermal_pip.copyTo(result(cv::Rect(x, y, pip_width, pip_height)));
    cv::rectangle(result, cv::Point(x - 2, y - 2), 
                  cv::Point(x + pip_width + 2, y + pip_height + 2),
                  cv::Scalar(255, 255, 255), 2);
    
    return result;
}

