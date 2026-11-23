#ifndef IR_THERMAL_SOURCE_H
#define IR_THERMAL_SOURCE_H

/**
 * @brief GL-0387: the seam between CIRCamera and its temperature source.
 *
 * @details One thermal source delivers frames until close(). CIRCamera
 * owns exactly one instance and picks it by name through
 * CThermalSourceFactory (GL-0207): the config key
 * camera.thermal_driver selects the registered driver, so production
 * keeps the MI48 serial device and a sim build can register a feed
 * driven source instead.
 *
 * The frame callback contract is the MI48 SDK's own
 * (SerialCommandSender::FrameCallback): temperatures is a flat vector
 * of rows*cols floats in COLUMN-major order (temperatures[c*rows + r]
 * is the cell at row r, col c), rows x cols the sensor grid.
 */

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "../de_common/helpers/de_driver_factory.hpp"

namespace de
{
namespace ir_camera
{

/// one thermal frame from any source; same shape the MI48 SDK delivers
using ThermalFrameCallback = std::function<void(const std::vector<float>& temperatures,
                                              const uint16_t rows,
                                              const uint16_t cols)>;

class CThermalSource
{
public:
    virtual ~CThermalSource () = default;

    /**
     * @brief Open the source and start delivering frames to callback.
     * @param port the hardware device path for hardware sources; sim
     *        sources ignore it.
     * @return false when the source cannot start.
     */
    virtual bool open (const std::string& port,
                       const ThermalFrameCallback& callback) = 0;

    /// stop delivery and release the device; safe when never opened
    virtual void close () = 0;
};

/// config camera.thermal_driver -> a thermal source (GL-0207 factory)
using CThermalSourceFactory = de::helpers::DeDriverFactory<std::unique_ptr<CThermalSource>>;

/// the production MI48 serial source; main.cpp registers it as "mi48"
std::unique_ptr<CThermalSource> createMI48ThermalSource ();

}
}

#endif // IR_THERMAL_SOURCE_H
