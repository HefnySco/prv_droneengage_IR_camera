/**
 * @file test_ir_sim.cpp
 * @brief GL-0387: CIRCameraSim - the feed-driven thermal source.
 *
 * Proves: a thermal_spots message renders one MI48-shaped frame
 * (rows=80, cols=62, column-major flat vector); a hot spot projects
 * into the sensor grid and detectHotspots reports it in the upright
 * frame; delivery stops when the feed goes silent; the same seed and
 * the same feed give byte-identical grids.
 *
 * Build & run:  make -C test test_ir_sim && ./test/test_ir_sim
 */

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#define DE_SIM_BUILD 1
#include "../src/ir_camera/ir_camera_sim.hpp"
#include "../src/ir_camera/hotspot_detector.hpp"
#include "../src/de_common/de_sim/de_sim_context.hpp"

namespace
{

int failures = 0;

void check (const bool ok, const char* name)
{
    if (ok) std::printf("PASS %s\n", name);
    else { std::printf("FAIL %s\n", name); ++failures; }
}

// the MI48 native grid the callback contract carries
const uint16_t SENSOR_ROWS = 80;
const uint16_t SENSOR_COLS = 62;

// pick a free UDP port by binding :0 and reading it back
int freeUdpPort ()
{
    const int probe = ::socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = ::htonl(INADDR_LOOPBACK);
    addr.sin_port        = 0;
    if (::bind(probe, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        ::close(probe);
        return 0;
    }
    socklen_t len = sizeof(addr);
    ::getsockname(probe, reinterpret_cast<struct sockaddr*>(&addr), &len);
    const int port = ntohs(addr.sin_port);
    ::close(probe);
    return port;
}

void sendDgram (const int port, const std::string& text)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in dst;
    std::memset(&dst, 0, sizeof(dst));
    dst.sin_family      = AF_INET;
    dst.sin_addr.s_addr = ::htonl(INADDR_LOOPBACK);
    dst.sin_port        = ::htons(static_cast<uint16_t>(port));
    ::sendto(fd, text.data(), text.size(), 0,
             reinterpret_cast<const struct sockaddr*>(&dst), sizeof(dst));
    ::close(fd);
}

bool waitFor (const std::function<bool()>& pred, const int ms = 1500)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

// capture the driver's delivered frames on a mutex-free handoff (the
// feed thread renders; the test polls the atomics)
struct FrameSink
{
    std::atomic<int>              count {0};
    std::vector<float>            last_temps;
    uint16_t                      last_rows = 0;
    uint16_t                      last_cols = 0;

    de::ir_camera::ThermalFrameCallback callback ()
    {
        return [this](const std::vector<float>& temps, const uint16_t rows, const uint16_t cols) {
            last_temps = temps;
            last_rows  = rows;
            last_cols  = cols;
            ++count;
        };
    }
};

// rebuild the sensor grid the same way CIRCamera::onThermalFrame does:
// temperatures[c*rows + r] is the cell at row r, col c
cv::Mat toMat (const std::vector<float>& temps, const uint16_t rows, const uint16_t cols)
{
    cv::Mat m(rows, cols, CV_32F);
    for (uint16_t c = 0; c < cols; ++c)
        for (uint16_t r = 0; r < rows; ++r)
            m.at<float>(r, c) = temps[c * rows + r];
    return m;
}

} // namespace

int main ()
{
    // a sim run: seed + feed port + truth path through the context
    const int port = freeUdpPort();
    check(port > 0, "a free UDP port found");

    {
        Json_de config;
        config["sim"] = Json_de::parse(
            "{\"enabled\":true,\"seed\":7,\"unit\":\"mast\","
            "\"clock\":{\"mode\":\"wall\"},"
            "\"feed\":{\"port\":" + std::to_string(port) + "},"
            "\"truth_path\":\"/tmp/test_ir_sim.jsonl\"}");
        check(de::sim::context().load(config), "sim config loads");
    }

    // the factory path main_sim.cpp registers
    check(de::ir_camera::CThermalSourceFactory::add(
              "ir_camera_sim", &de::ir_camera::createIRCameraSimSource),
          "ir_camera_sim registers");

    FrameSink sink;
    std::unique_ptr<de::ir_camera::CThermalSource> source;
    std::string error;
    check(de::ir_camera::CThermalSourceFactory::create(
              "IR_Camera_Sim", source, error) && source,
          "factory create is case-insensitive");
    check(source->open("", sink.callback()), "driver opens on the sim feed");

    // ---- one hot spot renders and detectHotspots reports it ----
    sendDgram(port, R"({"kind":"thermal_spots","t_ms":1000,
        "data":{"ambient_c":20.0,
                "spots":[{"box":[0.4,0.4,0.1,0.1],"temp_c":40.0}]}})");
    check(waitFor([&]{ return sink.count.load() == 1; }),
          "one feed message delivers one frame");
    check(sink.last_rows == SENSOR_ROWS && sink.last_cols == SENSOR_COLS,
          "frame carries the MI48 grid shape");

    {
        const cv::Mat grid = toMat(sink.last_temps, sink.last_rows, sink.last_cols);

        // the spot lands inside the sensor cells its upright box maps
        // to: rows [80*(1-0.5), 80*(1-0.4)) = [40,48), cols [62*0.4,
        // 62*0.5) = [25,31)
        check(grid.at<float>(44, 28) == 40.0f, "spot temp stamps the sensor cells");
        check(grid.at<float>(44, 60) < 25.0f, "cells outside the spot stay ambient");

        // the real detector must find the spot in the upright frame
        de::ir_camera::HotspotConfig cfg;
        cfg.min_delta_c = 8.0;
        const de::ai::ObservationFrame found =
            de::ir_camera::detectHotspots(grid, cfg, "DE-THERMAL", 0);
        bool contains = false;
        for (const auto& o : found.obs)
        {
            if (o.cls == "hotspot" && 0.45 >= o.x && 0.45 <= o.x + o.w
                && 0.45 >= o.y && 0.45 <= o.y + o.h)
            {
                contains = true;
            }
        }
        check(contains, "detectHotspots finds a hotspot containing the spot");
    }

    // ---- equal seed and equal feed give byte-identical grids ----
    const std::vector<float> first = sink.last_temps;
    sendDgram(port, R"({"kind":"thermal_spots","t_ms":1000,
        "data":{"ambient_c":20.0,
                "spots":[{"box":[0.4,0.4,0.1,0.1],"temp_c":40.0}]}})");
    check(waitFor([&]{ return sink.count.load() == 2; }),
          "a repeated message delivers a second frame");
    check(sink.last_temps == first, "same t_ms renders a byte-identical grid");

    sendDgram(port, R"({"kind":"thermal_spots","t_ms":2000,
        "data":{"ambient_c":20.0,
                "spots":[{"box":[0.4,0.4,0.1,0.1],"temp_c":40.0}]}})");
    check(waitFor([&]{ return sink.count.load() == 3; }),
          "a later tick delivers a third frame");
    check(sink.last_temps != first, "a new t_ms draws fresh noise");

    // ---- feed silence stops frame delivery ----
    const int frames_so_far = sink.count.load();
    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    check(sink.count.load() == frames_so_far,
          "no thermal message for two seconds means no frames");

    // a message after the silence delivers again
    sendDgram(port, R"({"kind":"thermal_spots","t_ms":3000,
        "data":{"ambient_c":22.0,"spots":[]}})");
    check(waitFor([&]{ return sink.count.load() == frames_so_far + 1; }),
          "delivery resumes on the next feed message");

    source->close();
    source.reset();

    // ---- unknown driver names the registered drivers ----
    std::unique_ptr<de::ir_camera::CThermalSource> unknown;
    check(!de::ir_camera::CThermalSourceFactory::create("nope", unknown, error)
          && error.find("ir_camera_sim") != std::string::npos,
          "unknown driver lists the registered names");

    std::printf("%s\n", failures == 0 ? "ALL PASS" : "FAILURES PRESENT");
    return failures == 0 ? 0 : 1;
}
