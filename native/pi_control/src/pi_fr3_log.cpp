#include "pi_fr3_log.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>

#include "json/json.hpp"
#include "pi_info.hpp"

FR3Log::FR3Log(const std::string& path, const std::string& metadata)
    : path_(path), ring_(kCapacity) {
    // The field list is the record layout, in order; the reader builds its
    // dtype from it and checks record_bytes.
    nlohmann::json fields = nlohmann::json::array();
    for (const char* name : {"cycle", "monotonic_ns"}) fields.push_back({name, "<u8", 1});
    for (const char* name : {"robot_time_s", "success_rate", "load_mass"}) {
        fields.push_back({name, "<f8", 1});
    }
    fields.push_back({"load_center", "<f8", 3});
    for (const char* name : {"q", "dq", "q_target", "tau_command", "tau_J_d", "tau_J", "dtau_J",
                             "tau_ext", "theta", "dtheta", "gravity", "coriolis"}) {
        fields.push_back({name, "<f8", 7});
    }
    const nlohmann::json header = {
        {"format", "openpi_control.fr3_log"},
        {"version", 1},
        {"record_bytes", sizeof(FR3LogRecord)},
        {"fields", fields},
        {"metadata", nlohmann::json::parse(metadata)},
    };
    const std::string line = header.dump() + "\n";
    file_ = std::fopen(path.c_str(), "wb");
    if (file_ == nullptr) {
        throw std::runtime_error("cannot open FR3 log " + path + ": " + std::strerror(errno));
    }
    if (std::fwrite(line.data(), 1, line.size(), file_) != line.size() || std::fflush(file_) != 0) {
        std::fclose(file_);
        throw std::runtime_error("cannot write FR3 log " + path);
    }
    writer_ = std::thread(&FR3Log::write_loop, this);
}

FR3Log::~FR3Log() {
    stop_.store(true, std::memory_order_release);
    if (writer_.joinable()) writer_.join();
    if (std::fflush(file_) != 0) write_failed_ = true;
    std::fclose(file_);
    const uint64_t written = tail_.load(std::memory_order_relaxed);
    if (write_failed_) {
        PI_ERROR("FR3 log %s: write failed; the file is incomplete", path_.c_str());
    } else if (dropped() > 0) {
        PI_WARN("FR3 log %s: %llu cycles written, %llu dropped (ring full)", path_.c_str(),
                static_cast<unsigned long long>(written), static_cast<unsigned long long>(dropped()));
    } else {
        PI_INFO("DriverFR3", InfoLevel::ESSENTIAL_0, "FR3 log %s: %llu cycles written",
                path_.c_str(), static_cast<unsigned long long>(written));
    }
}

void FR3Log::push(const FR3LogRecord& record) noexcept {
    const uint64_t head = head_.load(std::memory_order_relaxed);
    if (head - tail_.load(std::memory_order_acquire) >= kCapacity) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    ring_[head % kCapacity] = record;
    head_.store(head + 1, std::memory_order_release);
}

void FR3Log::drain() {
    const uint64_t head = head_.load(std::memory_order_acquire);
    uint64_t tail = tail_.load(std::memory_order_relaxed);
    while (tail < head) {
        const uint64_t start = tail % kCapacity;
        const uint64_t count = std::min(head - tail, kCapacity - start);
        if (!write_failed_ &&
            std::fwrite(&ring_[start], sizeof(FR3LogRecord), count, file_) != count) {
            write_failed_ = true;
        }
        tail += count;
        tail_.store(tail, std::memory_order_release);
    }
}

void FR3Log::write_loop() {
    while (!stop_.load(std::memory_order_acquire)) {
        drain();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    drain();
}
