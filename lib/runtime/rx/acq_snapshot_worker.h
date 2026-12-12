// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <atomic>
#include <complex>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace openuwb::runtime::rx {
// Producer owns samples until publish. The worker hands ownership back by
// clearing busy after all candidate windows have been copied into pool jobs.
class AcqSnapshotWorker {
    std::function<void()> scan_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool stopping_ = false;
    std::atomic<bool> busy_{false};
    std::exception_ptr error_;
    std::thread thread_;
public:
    std::vector<std::complex<int16_t>> samples;
    explicit AcqSnapshotWorker(size_t capacity, std::function<void()> scan)
        : scan_(std::move(scan)), samples(capacity)
    {
        if (!capacity) return;
        thread_ = std::thread([this] {
            std::unique_lock<std::mutex> lock(mutex_);
            for (;;) {
                cv_.wait(lock,[&]{return stopping_ || busy_.load();});
                if (!busy_) return;
                lock.unlock();
                try { scan_(); }
                catch (...) { error_ = std::current_exception(); }
                lock.lock();
                busy_ = false;
            }
        });
    }
    bool busy() const {
        if (busy_) return true;
        if (error_) std::rethrow_exception(error_);
        return false;
    }
    void publish() {
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = true;
        cv_.notify_one();
    }
    void stop() {
        if (!thread_.joinable()) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_one();
        thread_.join();
    }
    ~AcqSnapshotWorker() { stop(); }
};
}
