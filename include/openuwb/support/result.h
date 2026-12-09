/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Lightweight control-plane result type: `Result<T, Error>` carries either
 * a value or a structured error, mirroring std::expected usage habits
 * without exceptions anywhere on the path.  Construction goes through the
 * `Ok` / `Err` factories; `value()` / `error()` have the usual expected
 * precondition (the corresponding alternative must be active).
 *
 * Scope discipline: this type is for control-plane surfaces (resource
 * location, configuration validation, engine/app startup).  The per-sample /
 * per-chip / per-frame DSP hot paths in dsp/phy/sic/sensing must NOT route
 * through Result: they stay `noexcept` with compact enum status codes and
 * zero allocation on the `--sic off` path.
 */

#pragma once

#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

namespace openuwb {
namespace support {

enum class ErrorCode {
    InvalidArgument,
    InvalidConfig,
    ResourceNotFound,
    IoError,
    DeviceError,
    Timeout,
    Unsupported,
    InternalError,
};

inline const char* error_code_name(ErrorCode code) noexcept
{
    switch (code) {
    case ErrorCode::InvalidArgument:
        return "InvalidArgument";
    case ErrorCode::InvalidConfig:
        return "InvalidConfig";
    case ErrorCode::ResourceNotFound:
        return "ResourceNotFound";
    case ErrorCode::IoError:
        return "IoError";
    case ErrorCode::DeviceError:
        return "DeviceError";
    case ErrorCode::Timeout:
        return "Timeout";
    case ErrorCode::Unsupported:
        return "Unsupported";
    case ErrorCode::InternalError:
        return "InternalError";
    }
    return "Unknown";
}

struct Error {
    ErrorCode code = ErrorCode::InternalError;
    std::string message;

    Error() = default;
    Error(ErrorCode c, std::string msg)
        : code(c), message(std::move(msg))
    {
    }

    // Return a copy with `prefix` prepended (unchanged when prefix is
    // empty), so each control-plane layer can add its own context.
    Error with_context(std::string_view prefix) const
    {
        if (prefix.empty())
            return *this;
        Error out = *this;
        out.message = std::string(prefix) + ": " + out.message;
        return out;
    }
};

template <typename T, typename E = Error>
class Result {
public:
    using value_type = T;
    using error_type = E;

    static Result Ok(T value)
    {
        return Result(std::in_place_type<T>, std::move(value));
    }

    static Result Err(E error)
    {
        return Result(std::in_place_type<E>, std::move(error));
    }

    // Convenience for the default Error type.
    static Result Err(ErrorCode code, std::string message)
    {
        return Err(E{ code, std::move(message) });
    }

    bool has_value() const noexcept { return storage_.index() == 0; }
    explicit operator bool() const noexcept { return has_value(); }

    // Precondition: has_value().
    T& value() & { return std::get<T>(storage_); }
    const T& value() const& { return std::get<T>(storage_); }
    T&& value() && { return std::get<T>(std::move(storage_)); }

    // Precondition: !has_value().
    E& error() & { return std::get<E>(storage_); }
    const E& error() const& { return std::get<E>(storage_); }
    E&& error() && { return std::get<E>(std::move(storage_)); }

    T value_or(T fallback) const& noexcept(
        std::is_nothrow_copy_constructible<T>::value)
    {
        return has_value() ? value() : fallback;
    }

    T value_or(T fallback) &&
    {
        return has_value() ? std::get<T>(std::move(storage_)) : fallback;
    }

private:
    template <typename U>
    Result(std::in_place_type_t<U>, U&& v)
        : storage_(std::in_place_type<U>, std::forward<U>(v))
    {
    }

    std::variant<T, E> storage_;
};

template <typename E>
class Result<void, E> {
public:
    using value_type = void;
    using error_type = E;

    static Result Ok() { return Result(std::in_place_type<std::monostate>); }

    static Result Err(E error)
    {
        return Result(std::in_place_type<E>, std::move(error));
    }

    static Result Err(ErrorCode code, std::string message)
    {
        return Err(E{ code, std::move(message) });
    }

    bool has_value() const noexcept { return storage_.index() == 0; }
    explicit operator bool() const noexcept { return has_value(); }

    void value() const noexcept {}
    const E& error() const& { return std::get<E>(storage_); }
    E&& error() && { return std::get<E>(std::move(storage_)); }

private:
    template <typename U>
    Result(std::in_place_type_t<U> t, U&& v = U{})
        : storage_(t, std::forward<U>(v))
    {
    }

    std::variant<std::monostate, E> storage_;
};

} // namespace support
} // namespace openuwb
