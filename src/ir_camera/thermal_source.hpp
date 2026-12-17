#ifndef IR_THERMAL_SOURCE_H
#define IR_THERMAL_SOURCE_H

/**
 * @brief GL-0387: the seam between CIRCamera and its temperature source.
 *
 * @details One thermal source delivers frames until close(). CIRCamera
 * picks the source driver by name through CThermalSourceFactory
 * (GL-0207): the config key camera.thermal_driver selects the registered
 * driver, so production keeps the MI48 serial device and a sim build can
 * register a feed driven source instead.
 *
 * GL-0406: CThermalSourceSupervisor sits on this seam. It owns the driver
 * instances, watches frame delivery and the driver's stream state, and
 * reopens the driver with a bounded back-off after a stall or a stream
 * exit. CIRCamera still sees one CThermalSource.
 *
 * The frame callback contract is the MI48 SDK's own
 * (SerialCommandSender::FrameCallback): temperatures is a flat vector
 * of rows*cols floats in COLUMN-major order (temperatures[c*rows + r]
 * is the cell at row r, col c), rows x cols the sensor grid.
 */

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../de_common/de_platform/de_driver_factory.hpp"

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

    /**
     * @brief true while the source's own read loop is alive.
     * @details Sources without an internal read loop keep the default.
     * The reconnect supervisor uses this as the immediate stream-exit
     * signal; frame staleness remains the backup for every driver.
     */
    virtual bool isStreamActive () const { return true; }
};

/// reconnect tuning for CThermalSourceSupervisor
struct ThermalReconnectConfig
{
    uint32_t stall_timeout_ms = 3000;
    uint32_t backoff_min_ms = 1000;
    uint32_t backoff_max_ms = 10000;
};

/// creates a fresh source for each open attempt
using CThermalSourceCreator = std::function<std::unique_ptr<CThermalSource>()>;

/**
 * @brief Reconnecting CThermalSource wrapper.
 *
 * The supervisor opens one fresh driver instance, watches for a frame
 * stall or a stream exit, closes that instance, and retries with a
 * doubling back-off bounded by ThermalReconnectConfig. Frames are
 * forwarded only from the current open generation, so a closing driver
 * cannot publish stale frames while a reconnect is in progress.
 */
class CThermalSourceSupervisor : public CThermalSource
{
public:
    CThermalSourceSupervisor (std::unique_ptr<CThermalSource> initial_source,
                              CThermalSourceCreator source_creator,
                              ThermalReconnectConfig config);
    ~CThermalSourceSupervisor () override;

    bool open (const std::string& port,
               const ThermalFrameCallback& callback) override;
    void close () override;
    bool isStreamActive () const override;

    uint64_t reconnectCount () const;
    uint64_t openAttemptCount () const;

private:
    enum class State
    {
        closed,
        online,
        reconnecting,
        recovering
    };

    void supervise ();
    bool openSource (const bool reconnect_open);
    void closeSource ();
    void onSourceFrame (const uint64_t generation,
                        const std::vector<float>& temperatures,
                        const uint16_t rows,
                        const uint16_t cols);
    static int64_t steadyNowMs ();

private:
    CThermalSourceCreator m_source_creator;
    ThermalReconnectConfig m_config;

    std::unique_ptr<CThermalSource> m_initial_source;
    std::unique_ptr<CThermalSource> m_source;
    std::thread m_supervisor_thread;
    ThermalFrameCallback m_frame_callback;
    std::string m_port;

    // serializes a driver open with the first frames it can emit, so a
    // recovery frame always sees the updated reconnect count and state
    std::mutex m_open_mutex;

    std::atomic<State> m_state {State::closed};
    std::atomic<bool> m_stop_requested {false};
    std::atomic<bool> m_accepting_frames {false};
    std::atomic<bool> m_waiting_recovery_frame {false};
    std::atomic<uint64_t> m_callback_generation {0};
    std::atomic<int64_t> m_last_frame_ms {0};
    std::atomic<uint64_t> m_reconnect_count {0};
    std::atomic<uint64_t> m_open_attempt_count {0};

    // supervisor-thread-only reconnect scheduling
    int64_t m_next_retry_ms = 0;
    uint32_t m_current_backoff_ms = 1000;
};

/// config camera.thermal_driver -> a thermal source (GL-0207 factory)
using CThermalSourceFactory = de::helpers::DeDriverFactory<std::unique_ptr<CThermalSource>>;

/// the production MI48 serial source; main.cpp registers it as "mi48"
std::unique_ptr<CThermalSource> createMI48ThermalSource ();

}
}

#endif // IR_THERMAL_SOURCE_H
