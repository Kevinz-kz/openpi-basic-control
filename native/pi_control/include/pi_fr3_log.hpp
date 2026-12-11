#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

// One 1 kHz control cycle as the FR3 node saw it: libfranka's measured state,
// the torque this node commanded (before libfranka's low-pass and rate limit;
// tau_J_d is what left them), the joint target the law tracked, and libfranka's
// model terms at that state. Everything a friction identification needs.
struct FR3LogRecord {
    uint64_t cycle = 0;         // control callback index since the log opened
    uint64_t monotonic_ns = 0;  // CLOCK_MONOTONIC at the callback (Python: time.monotonic_ns)
    double robot_time_s = 0;    // RobotState::time
    double success_rate = 0;    // RobotState::control_command_success_rate
    double load_mass = 0;       // RobotState::m_total (kg)
    std::array<double, 3> load_center{};  // RobotState::F_x_Ctotal (m, flange frame)
    std::array<double, 7> q{};
    std::array<double, 7> dq{};
    std::array<double, 7> q_target{};     // the law's joint target this cycle
    std::array<double, 7> tau_command{};  // the law's output, without gravity
    std::array<double, 7> tau_J_d{};      // commanded torque after libfranka, without gravity
    std::array<double, 7> tau_J{};
    std::array<double, 7> dtau_J{};
    std::array<double, 7> tau_ext{};      // RobotState::tau_ext_hat_filtered
    std::array<double, 7> theta{};        // motor positions
    std::array<double, 7> dtheta{};       // motor velocities
    std::array<double, 7> gravity{};      // Model::gravity(state): the configured load included
    std::array<double, 7> coriolis{};     // Model::coriolis(state)
};
static_assert(std::is_trivially_copyable_v<FR3LogRecord>);
static_assert(sizeof(FR3LogRecord) == 5 * 8 + 3 * 8 + 12 * 7 * 8, "FR3LogRecord is packed doubles");

// A binary file of FR3LogRecords behind a one-line JSON header that names the
// fields (openpi_control.fr3_log reads it). push() runs in the real-time
// callback: no allocation, no lock, no system call; a writer thread drains the
// ring to the file. A full ring drops the record and counts it.
class FR3Log {
   public:
    // Opens (truncates) path and writes the header; metadata is a JSON object
    // stored under "metadata". Throws std::runtime_error if the file cannot be
    // written.
    FR3Log(const std::string& path, const std::string& metadata);
    ~FR3Log();
    FR3Log(const FR3Log&) = delete;
    FR3Log& operator=(const FR3Log&) = delete;

    void push(const FR3LogRecord& record) noexcept;
    uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
    const std::string& path() const { return path_; }

   private:
    void write_loop();
    void drain();

    // 16 s at 1 kHz: the writer only has to keep up on average.
    static constexpr uint64_t kCapacity = 1 << 14;
    std::string path_;
    std::vector<FR3LogRecord> ring_;
    std::atomic<uint64_t> head_{0};
    std::atomic<uint64_t> tail_{0};
    std::atomic<uint64_t> dropped_{0};
    std::atomic<bool> stop_{false};
    std::FILE* file_ = nullptr;
    bool write_failed_ = false;
    std::thread writer_;
};
