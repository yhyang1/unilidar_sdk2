#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace unilidar_timing {

enum class TimestampMode { Host, DeviceAffine, DeviceRaw };
enum class ClockState { Host, Locking, Locked, Degraded };

inline TimestampMode parse_timestamp_mode(const std::string &value)
{
    if (value == "host") return TimestampMode::Host;
    if (value == "device_affine") return TimestampMode::DeviceAffine;
    if (value == "device_raw") return TimestampMode::DeviceRaw;
    throw std::invalid_argument(
        "timestamp_mode must be host, device_affine, or device_raw");
}

inline const char *to_string(TimestampMode mode)
{
    switch (mode) {
    case TimestampMode::Host: return "host";
    case TimestampMode::DeviceAffine: return "device_affine";
    case TimestampMode::DeviceRaw: return "device_raw";
    }
    return "unknown";
}

inline const char *to_string(ClockState state)
{
    switch (state) {
    case ClockState::Host: return "host";
    case ClockState::Locking: return "locking";
    case ClockState::Locked: return "locked";
    case ClockState::Degraded: return "degraded";
    }
    return "unknown";
}

inline double percentile(std::vector<double> values, double fraction)
{
    if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::sort(values.begin(), values.end());
    const auto index = static_cast<std::size_t>(
        std::llround(fraction * static_cast<double>(values.size() - 1)));
    return values[index];
}

struct WindowStats
{
    std::size_t count{};
    double median{};
    double p95{};
    double p99{};
    double minimum{};
    double maximum{};
};

inline WindowStats summarize(const std::deque<double> &values)
{
    WindowStats result;
    result.count = values.size();
    if (values.empty()) return result;
    std::vector<double> copy(values.begin(), values.end());
    result.minimum = *std::min_element(copy.begin(), copy.end());
    result.maximum = *std::max_element(copy.begin(), copy.end());
    result.median = percentile(copy, 0.50);
    result.p95 = percentile(copy, 0.95);
    result.p99 = percentile(copy, 0.99);
    return result;
}

class SlidingValues
{
public:
    explicit SlidingValues(std::size_t capacity = 2500) : capacity_(capacity) {}

    void push(double value)
    {
        if (!std::isfinite(value)) return;
        values_.push_back(value);
        while (values_.size() > capacity_) values_.pop_front();
    }

    WindowStats stats() const { return summarize(values_); }
    void clear() { values_.clear(); }

private:
    std::size_t capacity_;
    std::deque<double> values_;
};

struct ClockSample
{
    std::int64_t device_ns{};
    std::int64_t host_ns{};
};

struct AffineModel
{
    double scale{1.0};
    long double offset_ns{0.0L};
    WindowStats residual_us{};
    std::size_t samples{};
    bool valid{};

    std::int64_t map(std::int64_t device_ns) const
    {
        const long double mapped =
            static_cast<long double>(scale) * device_ns + offset_ns;
        if (mapped > std::numeric_limits<std::int64_t>::max() ||
            mapped < std::numeric_limits<std::int64_t>::min()) {
            throw std::overflow_error("mapped timestamp is outside int64 range");
        }
        return static_cast<std::int64_t>(std::llround(mapped));
    }
};

class DeviceClockMapper
{
public:
    DeviceClockMapper(double window_seconds = 10.0,
                      std::size_t minimum_samples = 500,
                      double maximum_residual_p99_us = 2000.0)
        : window_ns_(static_cast<std::int64_t>(window_seconds * 1.0e9)),
          minimum_samples_(minimum_samples),
          maximum_residual_p99_us_(maximum_residual_p99_us)
    {
    }

    bool add_sample(std::int64_t device_ns, std::int64_t host_ns)
    {
        if (device_ns <= 0 || host_ns <= 0) return false;
        if (!samples_.empty()) {
            const auto &last = samples_.back();
            if (device_ns <= last.device_ns ||
                host_ns <= last.host_ns ||
                device_ns - last.device_ns > 1000000000LL) {
                reset(ClockState::Degraded);
                samples_.push_back({device_ns, host_ns});
                return false;
            }
        }
        samples_.push_back({device_ns, host_ns});
        while (!samples_.empty() &&
               host_ns - samples_.front().host_ns > window_ns_) {
            samples_.pop_front();
        }
        if (state_ != ClockState::Locked) state_ = ClockState::Locking;
        if (samples_.size() < minimum_samples_) return false;
        ++samples_since_fit_;
        if (samples_since_fit_ < 128 && model_.valid) return locked();
        samples_since_fit_ = 0;
        return fit();
    }

    void reset(ClockState state = ClockState::Locking)
    {
        samples_.clear();
        model_ = {};
        state_ = state;
        stable_fits_ = 0;
        samples_since_fit_ = 0;
        previous_scale_.reset();
    }

    const AffineModel &model() const { return model_; }
    ClockState state() const { return state_; }
    bool locked() const { return state_ == ClockState::Locked && model_.valid; }

private:
    static std::pair<double, long double> least_squares(
        const std::vector<ClockSample> &samples)
    {
        const long double x0 = samples.front().device_ns;
        const long double y0 = samples.front().host_ns;
        long double sum_x = 0.0L;
        long double sum_y = 0.0L;
        for (const auto &sample : samples) {
            sum_x += static_cast<long double>(sample.device_ns) - x0;
            sum_y += static_cast<long double>(sample.host_ns) - y0;
        }
        const long double mean_x = sum_x / samples.size();
        const long double mean_y = sum_y / samples.size();
        long double covariance = 0.0L;
        long double variance = 0.0L;
        for (const auto &sample : samples) {
            const long double x =
                static_cast<long double>(sample.device_ns) - x0 - mean_x;
            const long double y =
                static_cast<long double>(sample.host_ns) - y0 - mean_y;
            covariance += x * y;
            variance += x * x;
        }
        if (variance <= 0.0L) return {0.0, 0.0L};
        const double scale = static_cast<double>(covariance / variance);
        const long double offset =
            y0 + mean_y - static_cast<long double>(scale) * (x0 + mean_x);
        return {scale, offset};
    }

    bool fit()
    {
        std::vector<ClockSample> working(samples_.begin(), samples_.end());
        auto [scale, offset] = least_squares(working);
        if (scale < 0.25 || scale > 4.0) return degrade();

        std::vector<double> residuals;
        residuals.reserve(working.size());
        for (const auto &sample : working) {
            residuals.push_back(static_cast<double>(
                sample.host_ns -
                (static_cast<long double>(scale) * sample.device_ns + offset)));
        }
        const double median = percentile(residuals, 0.50);
        std::vector<double> deviations;
        deviations.reserve(residuals.size());
        for (double residual : residuals) {
            deviations.push_back(std::abs(residual - median));
        }
        const double mad = std::max(1.0, percentile(deviations, 0.50));
        std::vector<ClockSample> filtered;
        filtered.reserve(working.size());
        for (std::size_t i = 0; i < working.size(); ++i) {
            if (std::abs(residuals[i] - median) <= 6.0 * mad + 50000.0) {
                filtered.push_back(working[i]);
            }
        }
        if (filtered.size() < minimum_samples_ * 8 / 10) return degrade();

        std::tie(scale, offset) = least_squares(filtered);
        std::vector<double> intercepts;
        intercepts.reserve(filtered.size());
        for (const auto &sample : filtered) {
            intercepts.push_back(static_cast<double>(
                sample.host_ns -
                static_cast<long double>(scale) * sample.device_ns));
        }
        offset = percentile(intercepts, 0.05);

        // An initial lock and every refit change the intercept.  Publishing
        // that raw intercept can move the emitted timestamp backwards when
        // the caller switches from host fallback to the affine model, or when
        // it replaces a previous affine model.  Anchor the map at the newest
        // accepted sample: the initial model joins its host-fallback sample;
        // later models join the prior affine map.  The newly estimated scale
        // still applies to following device-clock deltas, so this neither
        // smooths nor fills a real device-source gap.
        const auto anchor_device_ns = filtered.back().device_ns;
        if (model_.valid) {
            const auto previous_anchor_ns = model_.map(anchor_device_ns);
            const auto refit_anchor_ns = static_cast<long double>(scale) *
                anchor_device_ns + offset;
            offset += static_cast<long double>(previous_anchor_ns) -
                refit_anchor_ns;
        } else {
            const auto anchor_host_ns = filtered.back().host_ns;
            const auto initial_anchor_ns = static_cast<long double>(scale) *
                anchor_device_ns + offset;
            offset += static_cast<long double>(anchor_host_ns) -
                initial_anchor_ns;
        }

        std::deque<double> residual_us;
        for (const auto &sample : filtered) {
            residual_us.push_back(static_cast<double>(
                sample.host_ns -
                (static_cast<long double>(scale) * sample.device_ns + offset)) /
                1000.0);
        }
        const auto stats = summarize(residual_us);
        if (!std::isfinite(stats.p99) ||
            stats.p99 > maximum_residual_p99_us_) {
            return degrade();
        }

        if (previous_scale_ &&
            std::abs(scale - *previous_scale_) / *previous_scale_ < 0.001) {
            ++stable_fits_;
        } else {
            stable_fits_ = 1;
        }
        previous_scale_ = scale;
        model_ = {scale, offset, stats, filtered.size(), true};
        state_ = stable_fits_ >= 3 ? ClockState::Locked : ClockState::Locking;
        return locked();
    }

    bool degrade()
    {
        model_.valid = false;
        state_ = ClockState::Degraded;
        stable_fits_ = 0;
        return false;
    }

    std::int64_t window_ns_;
    std::size_t minimum_samples_;
    double maximum_residual_p99_us_;
    std::deque<ClockSample> samples_;
    AffineModel model_;
    ClockState state_{ClockState::Locking};
    std::size_t stable_fits_{};
    std::size_t samples_since_fit_{};
    std::optional<double> previous_scale_;
};

}  // namespace unilidar_timing
