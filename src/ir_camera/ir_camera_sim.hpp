#ifndef IR_CAMERA_SIM_H
#define IR_CAMERA_SIM_H

/**
 * @brief GL-0387: CIRCameraSim - the thermal source driven by the
 *        Studio feed instead of an MI48 on serial.
 *
 * @details Compiled into de_ir_camera_sim only: this header and its
 * .cpp sit behind #if DE_SIM_BUILD, so the production binary carries
 * no CIRCameraSim symbol (the release scan and `nm` check require 0).
 * Include it from sim-only translation units (main_sim.cpp, tests).
 */

#include "../de_common/de_platform/de_sim_gate.hpp"

#if DE_SIM_BUILD

#include "thermal_source.hpp"
#include "../de_common/de_sim/de_sensor_driver_base.hpp"

namespace de
{
namespace ir_camera
{

class CIRCameraSim : public CThermalSource, private de::sim::CSensorDriverBase
{
public:
    CIRCameraSim ();
    ~CIRCameraSim () override;

    /**
     * @brief Bind the sim feed and subscribe thermal_spots. The port
     *        argument is unused - there is no serial device.
     * @return false when the sim wiring cannot start (not a sim run,
     *         or the feed port is taken).
     */
    bool open (const std::string& port,
               const ThermalFrameCallback& callback) override;

    void close () override;

private:
    /// one thermal_spots feed message -> one rendered frame
    void onThermalSpots (const de::sim::FeedMessage& msg);

private:
    ThermalFrameCallback m_frame_callback;
};

/// main_sim.cpp registers this as "ir_camera_sim"
std::unique_ptr<CThermalSource> createIRCameraSimSource ();

}
}

#endif // DE_SIM_BUILD
#endif // IR_CAMERA_SIM_H
