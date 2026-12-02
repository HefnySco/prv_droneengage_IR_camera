/**
 * @file thermal_source_mi48.cpp
 * @brief GL-0387: the production thermal source - the MI48 sensor over
 *        serial, moved out of ir_camera.cpp unchanged.
 *
 * open() does what CIRCamera::initThermalCamera did: open the serial
 * port, initialize the camera, register the frame callback and run the
 * stream loop on its own thread. close() does the uninit() sequence:
 * stop the loop, join the thread, close the port.
 */

#include <atomic>
#include <iostream>
#include <thread>

#include "../de_common/helpers/colors.hpp"
#include "serial_mi48.hpp"
#include "thermal_source.hpp"

using namespace de::ir_camera;

namespace
{

class CThermalSourceMI48 : public CThermalSource
{
public:
    ~CThermalSourceMI48 () override { close(); }

    bool open (const std::string& port,
               const ThermalFrameCallback& callback) override
    {
        if (!m_sender.open_port(port))
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to open thermal port: "
                      << _INFO_CONSOLE_BOLD_TEXT << port
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            return false;
        }

        if (!m_sender.initialize_camera(true))
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to initialize thermal camera"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            m_sender.close_port();
            return false;
        }

        m_sender.send_and_receive_serial_command();
        int camera_type;
        m_sender.get_senxor_type(camera_type);

        m_sender.register_frame_callback(callback);

        m_stream_active = true;
        m_thermal_thread = std::thread([this]() {
            m_sender.start_stream(true);
            m_sender.loop_on_read();
            m_stream_active = false;
        });

        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Thermal camera initialized successfully"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return true;
    }

    void close () override
    {
        m_stream_active = false;
        m_sender.stop_loop();

        if (m_thermal_thread.joinable())
        {
            std::cout << _INFO_CONSOLE_TEXT << "Waiting for thermal thread to finish..."
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            m_thermal_thread.join();
            std::cout << _SUCCESS_CONSOLE_TEXT_ << "Thermal thread finished cleanly"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }

        m_sender.close_port();
    }

    bool isStreamActive () const override
    {
        return m_stream_active.load();
    }

private:
    SerialCommandSender m_sender;
    std::atomic<bool> m_stream_active {false};
    std::thread m_thermal_thread;
};

} // namespace

std::unique_ptr<CThermalSource> de::ir_camera::createMI48ThermalSource ()
{
    return std::unique_ptr<CThermalSource>(new CThermalSourceMI48());
}
