/**
 * @file ir_camera_sim.cpp
 * @brief GL-0387: CIRCameraSim - renders thermal_spots feed scenes into
 *        the same frame callback the MI48 serial source uses.
 *
 * One feed message renders one frame: a flat ambient grid, one seeded
 * noise draw per cell, then every spot stamped at its temp_c. The grid
 * is the MI48 native shape (rows=80, cols=62); a feed box is
 * normalized [0..1] in the upright frame the module reports (80 wide,
 * 62 tall), so the box maps back through the 90 degrees clockwise
 * rotation: upright_x = rows-1-sensor_row, upright_y = sensor_col.
 *
 * Determinism: the noise stream is rng("thermal_spots", t_ms), so the
 * same seed and the same feed give byte-identical grids. Frames exist
 * only when a thermal_spots message arrives - a silent feed stops
 * delivery at once, inside the 2 s staleness bound.
 */

#include "ir_camera_sim.hpp"

#if DE_SIM_BUILD

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>

#include "../de_common/helpers/colors.hpp"

using namespace de::ir_camera;

namespace
{
// the MI48 native grid the frame callback contract carries
constexpr uint16_t SENSOR_ROWS = 80;   // upright image width after the 90 CW rotation
constexpr uint16_t SENSOR_COLS = 62;   // upright image height

// per-cell sensor noise, well under the hotspot detector's min_delta_c
constexpr float NOISE_SIGMA_C = 0.3f;
}

CIRCameraSim::CIRCameraSim ()
    : de::sim::CSensorDriverBase("ir_camera_sim")
{
}

CIRCameraSim::~CIRCameraSim ()
{
    close();
}

bool CIRCameraSim::open (const std::string& port,
                         const ThermalFrameCallback& callback)
{
    (void) port;   // no serial device in a sim run

    if (!init())
    {
        if (!lastError().empty())
        {
            std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ir_camera_sim: " << lastError()
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        return false;
    }

    m_frame_callback = callback;
    onFeedKind("thermal_spots", [this](const de::sim::FeedMessage& msg) {
        onThermalSpots(msg);
    });

    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
              << "ir_camera_sim: thermal source on sim feed (thermal_spots)"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}

void CIRCameraSim::close ()
{
    uninit();
}

void CIRCameraSim::onThermalSpots (const de::sim::FeedMessage& msg)
{
    if (!m_frame_callback) return;

    const Json_de& data = msg.data;
    const float ambient_c = data.value("ambient_c", 20.0f);

    // flat ambient + one seeded noise draw per cell; the rng() stream is
    // keyed on the message timestamp, so replays are byte-identical
    std::mt19937_64 gen = rng("thermal_spots", msg.t_ms);
    std::normal_distribution<float> noise(0.0f, NOISE_SIGMA_C);

    // flat vector in the callback's column-major layout:
    // temperatures[c*SENSOR_ROWS + r] is the cell at row r, col c
    std::vector<float> temperatures((size_t) SENSOR_ROWS * SENSOR_COLS);
    for (uint16_t c = 0; c < SENSOR_COLS; ++c)
    {
        for (uint16_t r = 0; r < SENSOR_ROWS; ++r)
        {
            temperatures[c * SENSOR_ROWS + r] = ambient_c + noise(gen);
        }
    }

    // project each spot: its box is normalized in the upright frame
    // (SENSOR_ROWS wide, SENSOR_COLS tall); the sensor grid is that
    // frame rotated 90 degrees counterclockwise, so
    //   sensor_row = SENSOR_ROWS-1 - upright_x
    //   sensor_col = upright_y
    if (data.contains("spots") && data["spots"].is_array())
    {
        for (const Json_de& spot : data["spots"])
        {
            if (!spot.contains("box") || !spot["box"].is_array()
                || spot["box"].size() != 4 || !spot.contains("temp_c"))
            {
                continue;
            }
            const double x = spot["box"][0].get<double>();
            const double y = spot["box"][1].get<double>();
            const double w = spot["box"][2].get<double>();
            const double h = spot["box"][3].get<double>();
            const float  temp_c = spot["temp_c"].get<float>();

            const int row0 = std::clamp((int) std::lround(SENSOR_ROWS * (1.0 - x - w)),
                                        0, (int) SENSOR_ROWS);
            const int row1 = std::clamp((int) std::lround(SENSOR_ROWS * (1.0 - x)),
                                        0, (int) SENSOR_ROWS);
            const int col0 = std::clamp((int) std::lround(SENSOR_COLS * y),
                                        0, (int) SENSOR_COLS);
            const int col1 = std::clamp((int) std::lround(SENSOR_COLS * (y + h)),
                                        0, (int) SENSOR_COLS);

            for (int r = row0; r < row1; ++r)
            {
                for (int c = col0; c < col1; ++c)
                {
                    temperatures[c * SENSOR_ROWS + r] = temp_c;
                }
            }
        }
    }

    m_frame_callback(temperatures, SENSOR_ROWS, SENSOR_COLS);
}

std::unique_ptr<CThermalSource> de::ir_camera::createIRCameraSimSource ()
{
    return std::unique_ptr<CThermalSource>(new CIRCameraSim());
}

#endif // DE_SIM_BUILD
