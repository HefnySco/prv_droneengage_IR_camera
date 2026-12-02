/**
 * @file thermal_source_supervisor.cpp
 * @brief GL-0406: reconnect supervision at the CThermalSource seam.
 *
 * The supervisor treats every driver alike. A frame stall or a false
 * isStreamActive() closes the current driver. A fresh driver instance is
 * then opened with a doubling back-off. Frames carry a generation id so
 * frames from a closing driver cannot pass as frames from the new one.
 */

#include <algorithm>
#include <chrono>
#include <iostream>

#include "../de_common/helpers/colors.hpp"
#include "thermal_source.hpp"

using namespace de::ir_camera;

CThermalSourceSupervisor::CThermalSourceSupervisor (
    std::unique_ptr<CThermalSource> initial_source,
    CThermalSourceCreator source_creator,
    ThermalReconnectConfig config)
    : m_source_creator(std::move(source_creator)),
      m_config(config),
      m_initial_source(std::move(initial_source))
{
    m_config.stall_timeout_ms = std::max<uint32_t>(1, m_config.stall_timeout_ms);
    m_config.backoff_min_ms = std::max<uint32_t>(1, m_config.backoff_min_ms);
    m_config.backoff_max_ms = std::max<uint32_t>(m_config.backoff_min_ms,
                                                 m_config.backoff_max_ms);
    m_current_backoff_ms = m_config.backoff_min_ms;
}

CThermalSourceSupervisor::~CThermalSourceSupervisor ()
{
    close();
}

int64_t CThermalSourceSupervisor::steadyNowMs ()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool CThermalSourceSupervisor::open (const std::string& port,
                                     const ThermalFrameCallback& callback)
{
    if (m_state.load() != State::closed || m_supervisor_thread.joinable())
    {
        return false;
    }

    m_port = port;
    m_frame_callback = callback;
    m_stop_requested = false;
    m_waiting_recovery_frame = false;
    m_reconnect_count = 0;
    m_open_attempt_count = 0;
    m_current_backoff_ms = m_config.backoff_min_ms;
    m_last_frame_ms = steadyNowMs();

    if (!openSource(false))
    {
        closeSource();
        m_state = State::closed;
        return false;
    }

    m_state = State::online;
    m_supervisor_thread = std::thread([this]() { supervise(); });
    return true;
}

void CThermalSourceSupervisor::close ()
{
    m_stop_requested = true;

    if (m_supervisor_thread.joinable())
    {
        m_supervisor_thread.join();
    }

    closeSource();
    m_state = State::closed;
}

bool CThermalSourceSupervisor::isStreamActive () const
{
    const State state = m_state.load();
    return state == State::online || state == State::recovering;
}

uint64_t CThermalSourceSupervisor::reconnectCount () const
{
    return m_reconnect_count.load();
}

uint64_t CThermalSourceSupervisor::openAttemptCount () const
{
    return m_open_attempt_count.load();
}

bool CThermalSourceSupervisor::openSource (const bool reconnect_open)
{
    std::unique_ptr<CThermalSource> candidate;
    if (!reconnect_open && m_initial_source)
    {
        candidate = std::move(m_initial_source);
    }
    else if (m_source_creator)
    {
        candidate = m_source_creator();
    }

    if (!candidate)
    {
        return false;
    }

    bool opened = false;
    {
        std::lock_guard<std::mutex> open_lock(m_open_mutex);

        ++m_open_attempt_count;
        const uint64_t generation = ++m_callback_generation;
        if (reconnect_open)
        {
            m_waiting_recovery_frame = true;
        }

        m_accepting_frames = true;
        opened = candidate->open(m_port,
            [this, generation](const std::vector<float>& temperatures,
                               const uint16_t rows,
                               const uint16_t cols) {
                onSourceFrame(generation, temperatures, rows, cols);
            });

        if (!opened)
        {
            m_accepting_frames = false;
        }
        else
        {
            m_last_frame_ms = steadyNowMs();

            if (reconnect_open)
            {
                ++m_reconnect_count;
                m_state = State::recovering;
            }
        }
    }

    if (!opened)
    {
        // open_mutex is released first: a partially started driver can
        // have a callback waiting on it, and close() joins that thread.
        candidate->close();
        return false;
    }

    m_source = std::move(candidate);
    return true;
}

void CThermalSourceSupervisor::closeSource ()
{
    m_accepting_frames = false;
    ++m_callback_generation;

    if (m_source)
    {
        m_source->close();
        m_source.reset();
    }
}

void CThermalSourceSupervisor::onSourceFrame (
    const uint64_t generation,
    const std::vector<float>& temperatures,
    const uint16_t rows,
    const uint16_t cols)
{
    ThermalFrameCallback callback;
    bool recovered = false;
    uint64_t reconnect_count = 0;

    {
        std::lock_guard<std::mutex> open_lock(m_open_mutex);

        if (m_stop_requested.load()
            || !m_accepting_frames.load()
            || generation != m_callback_generation.load())
        {
            return;
        }

        m_last_frame_ms = steadyNowMs();

        if (m_waiting_recovery_frame.exchange(false))
        {
            m_state = State::online;
            recovered = true;
            reconnect_count = m_reconnect_count.load();
        }

        callback = m_frame_callback;
    }

    if (recovered)
    {
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
                  << "Thermal sensor recovered: frames resumed (reconnect_count="
                  << reconnect_count << ")"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (callback)
    {
        callback(temperatures, rows, cols);
    }
}

void CThermalSourceSupervisor::supervise ()
{
    const uint32_t check_interval_ms = std::max<uint32_t>(
        10, std::min<uint32_t>(100, std::max<uint32_t>(1, m_config.stall_timeout_ms / 4)));

    while (!m_stop_requested.load())
    {
        const int64_t now_ms = steadyNowMs();
        const State state = m_state.load();

        if ((state == State::online || state == State::recovering) && m_source)
        {
            const bool stream_active = m_source->isStreamActive();
            const bool stalled =
                (now_ms - m_last_frame_ms.load()) >= (int64_t) m_config.stall_timeout_ms;

            if (!stream_active || stalled)
            {
                if (state == State::online)
                {
                    std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                              << "Thermal sensor lost: "
                              << (stream_active ? "frames stopped" : "stream ended")
                              << " (reconnect_count=" << m_reconnect_count.load() << ")"
                              << _NORMAL_CONSOLE_TEXT_ << std::endl;
                }

                closeSource();
                m_state = State::reconnecting;
                m_next_retry_ms = steadyNowMs() + m_current_backoff_ms;
            }
        }

        if (m_state.load() == State::reconnecting && now_ms >= m_next_retry_ms)
        {
            if (openSource(true))
            {
                m_current_backoff_ms = m_config.backoff_min_ms;
            }
            else
            {
                const uint64_t doubled_backoff_ms =
                    static_cast<uint64_t>(m_current_backoff_ms) * 2;
                m_current_backoff_ms = static_cast<uint32_t>(std::min<uint64_t>(
                    m_config.backoff_max_ms,
                    std::max<uint64_t>(m_config.backoff_min_ms, doubled_backoff_ms)));
                m_next_retry_ms = steadyNowMs() + m_current_backoff_ms;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(check_interval_ms));
    }
}
