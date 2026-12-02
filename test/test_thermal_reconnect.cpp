/**
 * @file test_thermal_reconnect.cpp
 * @brief GL-0406: reconnect supervision through the real CIRCamera path.
 *
 * A fake CThermalSource stops frames, fails two opens, and then opens.
 * CIRCamera must reconnect it, must emit no observation callback while
 * frames are absent (so no hotspot obs 6546 can leave the module), and
 * must emit observations again when frames resume. A second loss uses
 * the fake's stream-active flag to prove a read-loop exit reconnects
 * before the frame-stall timeout.
 *
 * Build & run:  make -C test test_thermal_reconnect && ./test/test_thermal_reconnect
 */

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include "../src/de_common/de_databus/configFile.hpp"
#include "../src/ir_camera/ir_camera.hpp"

namespace
{

int failures = 0;

void check (const bool ok, const char* name)
{
    if (ok) std::printf("PASS %s\n", name);
    else { std::printf("FAIL %s\n", name); ++failures; }
}

bool waitFor (const std::function<bool()>& pred, const int ms = 2000)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

size_t countOccurrences (const std::string& text, const std::string& needle)
{
    size_t count = 0;
    size_t pos = 0;
    while ((pos = text.find(needle, pos)) != std::string::npos)
    {
        ++count;
        pos += needle.size();
    }
    return count;
}

class CoutCapture
{
public:
    void start ()
    {
        m_old = std::cout.rdbuf(m_capture.rdbuf());
    }

    std::string stop ()
    {
        if (m_old != nullptr)
        {
            std::cout.rdbuf(m_old);
            m_old = nullptr;
        }
        return m_capture.str();
    }

    ~CoutCapture ()
    {
        stop();
    }

private:
    std::ostringstream m_capture;
    std::streambuf* m_old = nullptr;
};

struct FakeSourceState
{
    std::mutex callback_mutex;
    de::ir_camera::ThermalFrameCallback frame_callback;
    std::atomic<int> open_attempts {0};
    std::atomic<int> failed_open_attempts {0};
    std::atomic<int> close_count {0};
    std::atomic<int> fail_open_count {0};
    std::atomic<bool> stream_active {false};

    void deliverFrame ()
    {
        de::ir_camera::ThermalFrameCallback callback;
        {
            std::lock_guard<std::mutex> lock(callback_mutex);
            callback = frame_callback;
        }
        if (!callback) return;

        constexpr uint16_t rows = 8;
        constexpr uint16_t cols = 8;
        std::vector<float> temperatures(rows * cols, 20.0f);
        for (uint16_t c = 2; c <= 3; ++c)
        {
            for (uint16_t r = 2; r <= 3; ++r)
            {
                temperatures[c * rows + r] = 40.0f;
            }
        }
        callback(temperatures, rows, cols);
    }

    void markStreamStopped ()
    {
        stream_active = false;
    }
};

class CFakeThermalSource : public de::ir_camera::CThermalSource
{
public:
    explicit CFakeThermalSource (std::shared_ptr<FakeSourceState> state)
        : m_state(std::move(state))
    {
    }

    bool open (const std::string& port,
               const de::ir_camera::ThermalFrameCallback& callback) override
    {
        (void) port;
        ++m_state->open_attempts;

        if (m_state->fail_open_count.load() > 0)
        {
            --m_state->fail_open_count;
            ++m_state->failed_open_attempts;
            return false;
        }

        {
            std::lock_guard<std::mutex> lock(m_state->callback_mutex);
            m_state->frame_callback = callback;
        }
        m_state->stream_active = true;
        return true;
    }

    void close () override
    {
        ++m_state->close_count;
        m_state->stream_active = false;
        std::lock_guard<std::mutex> lock(m_state->callback_mutex);
        m_state->frame_callback = nullptr;
    }

    bool isStreamActive () const override
    {
        return m_state->stream_active.load();
    }

private:
    std::shared_ptr<FakeSourceState> m_state;
};

class CTestCameraCallback : public de::ir_camera::CCallBack_IRCamera
{
public:
    void onObservations(const de::ai::ObservationFrame& frame) override
    {
        ++observation_calls;
        last_observation_count = static_cast<int>(frame.obs.size());
    }

    void onIRStatusChanged(const int& status) override
    {
        (void) status;
    }

    void onCameraOverlayHotCold(const float& hot_x, const float& hot_y,
                                const float& cold_x, const float& cold_y,
                                const float& marker_arm) override
    {
        (void) hot_x; (void) hot_y; (void) cold_x; (void) cold_y; (void) marker_arm;
    }

    void onCameraOverlayRemove() override
    {
    }

    std::atomic<int> observation_calls {0};
    std::atomic<int> last_observation_count {0};
};

} // namespace

int main ()
{
    const std::string config_path =
        "/tmp/test_ir_camera_reconnect_" + std::to_string(::getpid()) + ".json";

    {
        std::ofstream config(config_path);
        config << R"({
            "camera": {"thermal_driver": "fake_reconnect"},
            "thermal_reconnect": {
                "stall_timeout_ms": 500,
                "backoff_min_ms": 20,
                "backoff_max_ms": 40
            },
            "hotspot": {
                "min_delta_c": 8.0,
                "min_temp_c": -50.0,
                "min_area_px": 2,
                "max_spots": 5,
                "coldspot_enabled": false
            },
            "cam_id": "TEST-THERMAL"
        })";
    }

    de::CConfigFile::getInstance().initConfigFile(config_path.c_str());

    std::shared_ptr<FakeSourceState> fake_state(new FakeSourceState());
    de::ir_camera::CThermalSourceFactory::reset();
    check(de::ir_camera::CThermalSourceFactory::add(
              "fake_reconnect",
              [fake_state]() -> std::unique_ptr<de::ir_camera::CThermalSource> {
                  return std::unique_ptr<de::ir_camera::CThermalSource>(
                      new CFakeThermalSource(fake_state));
              }),
          "fake thermal source registers");

    CTestCameraCallback callback;
    de::ir_camera::CIRCamera camera(&callback);
    check(camera.init("", "", 1, "", false, 1, false, false),
          "IR camera initializes with the fake source");
    camera.start();

    fake_state->deliverFrame();
    check(waitFor([&]{ return callback.observation_calls.load() >= 1; }),
          "the first frame produces an observation callback");
    check(callback.last_observation_count.load() > 0,
          "the first observation frame contains a hotspot");

    const int observations_before_gap = callback.observation_calls.load();
    fake_state->fail_open_count = 2;

    CoutCapture capture;
    capture.start();

    // The fake now stays silent. The supervisor must detect the frame
    // stall, fail two reopen attempts, and succeed on the third.
    check(waitFor([&]{ return fake_state->open_attempts.load() >= 4; }, 3000),
          "two failed opens are followed by a successful reopen");
    check(fake_state->failed_open_attempts.load() == 2,
          "exactly two reopen attempts failed");

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    check(callback.observation_calls.load() == observations_before_gap,
          "no observation callback fires while frames are absent");

    fake_state->deliverFrame();
    check(waitFor([&]{ return callback.observation_calls.load() > observations_before_gap; }),
          "frames and observation callbacks resume after reconnect");

    // A read-loop exit is an immediate loss signal. It must not wait for
    // the 500 ms frame-stall timeout used by this test.
    const int observations_before_stream_end = callback.observation_calls.load();
    const int opens_before_stream_end = fake_state->open_attempts.load();
    fake_state->markStreamStopped();
    check(waitFor([&]{ return fake_state->open_attempts.load() > opens_before_stream_end; }, 250),
          "a stream exit triggers reconnect before the stall timeout");

    fake_state->deliverFrame();
    check(waitFor([&]{ return callback.observation_calls.load() > observations_before_stream_end; }),
          "frames resume after the stream-exit reconnect");

    camera.uninit();
    const std::string logs = capture.stop();

    std::istringstream log_lines(logs);
    std::string log_line;
    while (std::getline(log_lines, log_line))
    {
        if (log_line.find("Thermal sensor") != std::string::npos)
        {
            std::printf("LOG %s\n", log_line.c_str());
        }
    }

    check(countOccurrences(logs, "Thermal sensor lost") == 2,
          "each sensor loss writes one log line");
    check(countOccurrences(logs, "Thermal sensor recovered") == 2,
          "each recovery writes one log line");
    check(logs.find("reconnect_count=1") != std::string::npos,
          "the first recovery is counted");
    check(logs.find("reconnect_count=2") != std::string::npos,
          "the second recovery is counted");

    ::remove(config_path.c_str());

    std::printf("%s\n", failures == 0 ? "ALL PASS" : "FAILURES PRESENT");
    return failures == 0 ? 0 : 1;
}
