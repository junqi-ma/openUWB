/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Generic bounded slot pool for multi-threaded runtime engines.
 *
 * Slots are allocated once.  submit() acquires a free slot, lets the caller
 * fill it *outside* the queue mutex, then publishes it.  A full pool returns
 * false immediately so the producer can count dropped admissions instead of
 * blocking the stream.  Workers drain every admitted slot on stop() and any
 * worker exception is propagated through start()/failure().
 */

#pragma once

#include <openuwb/support/condition_variable.h>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace openuwb {
namespace runtime {

template <typename SlotT>
class BoundedSlotPool
{
public:
    class WorkerLoop
    {
    public:
        template <class ProcessFn>
        void run(ProcessFn&& process_fn)
        {
            pool_.mark_ready();
            for (;;) {
                size_t slot = 0;
                if (!pool_.pop_pending(slot))
                    return;
                process_fn(*pool_.slots_[slot]);
                pool_.release_slot(slot);
            }
        }

    private:
        friend class BoundedSlotPool;
        explicit WorkerLoop(BoundedSlotPool& pool) : pool_(pool) {}
        BoundedSlotPool& pool_;
    };

    explicit BoundedSlotPool(size_t capacity)
        : BoundedSlotPool(capacity, [] { return SlotT{}; })
    {
    }

    BoundedSlotPool(size_t capacity, std::function<SlotT()> make_slot)
        : pending_(capacity)
    {
        slots_.reserve(capacity);
        free_.reserve(capacity);
        for (size_t i = 0; i < capacity; ++i) {
            slots_.push_back(std::make_unique<SlotT>(make_slot()));
            free_.push_back(i);
        }
    }

    template <class... Args>
    BoundedSlotPool(size_t capacity, std::in_place_t, const Args&... args)
        : pending_(capacity)
    {
        slots_.reserve(capacity);
        free_.reserve(capacity);
        for (size_t i = 0; i < capacity; ++i) {
            slots_.push_back(std::make_unique<SlotT>(args...));
            free_.push_back(i);
        }
    }

    ~BoundedSlotPool() { stop(); }

    BoundedSlotPool(const BoundedSlotPool&) = delete;
    BoundedSlotPool& operator=(const BoundedSlotPool&) = delete;

    /// Acquire a free slot, fill it outside the lock, then publish it.
    /// Returns false when the pool is full or stopping.
    template <class FillFn>
    bool submit(FillFn&& fill)
    {
        size_t slot = 0;
        {
            std::lock_guard<std::mutex> l(mutex_);
            if (stopping_ || free_.empty())
                return false;
            slot = free_.back();
            free_.pop_back();
        }
        fill(*slots_[slot]);
        {
            std::lock_guard<std::mutex> l(mutex_);
            pending_[(pending_head_ + pending_count_) % pending_.size()] = slot;
            ++pending_count_;
        }
        cv_.notify_one();
        return true;
    }

    template <class WorkerMain>
    void start(size_t num_workers, WorkerMain&& worker_main)
    {
        stop();
        {
            std::lock_guard<std::mutex> l(mutex_);
            stopping_ = false;
            ready_ = 0;
            error_.clear();
        }
        try {
            for (size_t worker = 0; worker < num_workers; ++worker) {
                threads_.emplace_back([this, worker, worker_main]() mutable {
                    try {
                        WorkerLoop loop(*this);
                        worker_main(worker, loop);
                    } catch (const std::exception& e) {
                        std::lock_guard<std::mutex> l(mutex_);
                        if (error_.empty())
                            error_ = e.what();
                        stopping_ = true;
                        cv_.notify_all();
                        state_cv_.notify_all();
                    } catch (...) {
                        std::lock_guard<std::mutex> l(mutex_);
                        if (error_.empty())
                            error_ = "worker raised a non-standard exception";
                        stopping_ = true;
                        cv_.notify_all();
                        state_cv_.notify_all();
                    }
                });
            }
            std::unique_lock<std::mutex> l(mutex_);
            cv_.wait(l, [&] { return ready_ == num_workers || !error_.empty(); });
            if (!error_.empty())
                throw std::runtime_error(error_);
        } catch (...) {
            stop();
            throw;
        }
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> l(mutex_);
            stopping_ = true;
        }
        cv_.notify_all();
        state_cv_.notify_all();
        for (auto& t : threads_) {
            if (t.joinable())
                t.join();
        }
        threads_.clear();
    }

    size_t capacity() const
    {
        std::lock_guard<std::mutex> l(mutex_);
        return slots_.size();
    }

    size_t backlog() const
    {
        std::lock_guard<std::mutex> l(mutex_);
        return slots_.size() - free_.size();
    }

    std::string failure() const
    {
        std::lock_guard<std::mutex> l(mutex_);
        return error_;
    }

    bool wait_for_free_slot(std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> l(mutex_);
        return state_cv_.wait_for(
            l, timeout, [&] { return stopping_ || !free_.empty(); });
    }

    bool wait_drained_or_timeout(std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> l(mutex_);
        return state_cv_.wait_for(l, timeout, [&] {
            return stopping_ || free_.size() == slots_.size();
        });
    }

    // Slots are immutable as a collection. Visitors may read only fields
    // that are independently synchronized.
    template <class Visit>
    void visit_slots(Visit&& visit) const
    {
        for (const auto& slot : slots_)
            visit(static_cast<const SlotT&>(*slot));
    }

    template <class Predicate>
    bool wait_for_state(Predicate&& ready)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        state_cv_.wait(lock, [&] { return stopping_ || ready(); });
        return ready();
    }

    template <class Predicate>
    bool wait_for_state(Predicate&& ready, std::chrono::microseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        state_cv_.wait_for(lock, timeout, [&] { return stopping_ || ready(); });
        return ready();
    }

    template <class Update>
    void publish_state(Update&& update)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            update();
        }
        state_cv_.notify_all();
    }

private:
    void mark_ready()
    {
        std::lock_guard<std::mutex> l(mutex_);
        ++ready_;
        cv_.notify_all();
    }

    bool pop_pending(size_t& slot)
    {
        std::unique_lock<std::mutex> l(mutex_);
        cv_.wait(l, [&] { return stopping_ || pending_count_ != 0; });
        if (pending_count_ == 0)
            return false;
        slot = pending_[pending_head_];
        pending_head_ = (pending_head_ + 1) % pending_.size();
        --pending_count_;
        return true;
    }

    void release_slot(size_t slot)
    {
        {
            std::lock_guard<std::mutex> l(mutex_);
            free_.push_back(slot);
        }
        state_cv_.notify_all();
    }

    mutable std::mutex mutex_;
    support::ConditionVariable cv_;
    support::ConditionVariable state_cv_;
    std::vector<std::unique_ptr<SlotT>> slots_;
    std::vector<size_t> free_, pending_;
    size_t pending_head_ = 0;
    size_t pending_count_ = 0;
    std::vector<std::thread> threads_;
    size_t ready_ = 0;
    bool stopping_ = false;
    std::string error_;
};

} // namespace runtime
} // namespace openuwb
