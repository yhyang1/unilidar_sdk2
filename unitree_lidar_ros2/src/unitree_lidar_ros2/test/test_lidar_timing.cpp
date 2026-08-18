#include "lidar_timing.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace unilidar_timing;

int main()
{
    assert(parse_timestamp_mode("host") == TimestampMode::Host);
    assert(parse_timestamp_mode("device_affine") == TimestampMode::DeviceAffine);
    assert(parse_timestamp_mode("device_raw") == TimestampMode::DeviceRaw);

    DeviceClockMapper mapper(10.0, 500, 2000.0);
    const std::int64_t device_start = 1000000000000LL;
    const std::int64_t host_start = 1700000000000000000LL;
    for (int i = 0; i < 1200; ++i) {
        const auto device = device_start + static_cast<std::int64_t>(i) * 2000000;
        const auto jitter = (i % 97 == 0) ? 250000 : (i % 11) * 1000;
        const auto host = host_start + static_cast<std::int64_t>(i) * 4000000 +
                          jitter;
        mapper.add_sample(device, host);
    }
    assert(mapper.locked());
    assert(std::abs(mapper.model().scale - 2.0) < 0.002);
    assert(mapper.model().residual_us.p99 < 500.0);

    // The first affine model must join the host-fallback sample that produced
    // it. Otherwise the later lock transition can publish a backwards Header.
    DeviceClockMapper initial_mapper(10.0, 10, 2000.0);
    for (int i = 0; i < 10; ++i) {
        const auto device = device_start + static_cast<std::int64_t>(i) * 2000000;
        const auto host = host_start + static_cast<std::int64_t>(i) * 4000000 +
            ((i % 11) * 1000);
        initial_mapper.add_sample(device, host);
    }
    const auto initial_device = device_start + 9LL * 2000000LL;
    const auto initial_host = host_start + 9LL * 4000000LL + ((9 % 11) * 1000);
    assert(std::abs(initial_mapper.model().map(initial_device) - initial_host) <= 1);

    const auto mapped = mapper.model().map(device_start + 1000LL * 2000000LL);
    const auto expected = host_start + 1000LL * 4000000LL;
    assert(std::abs(mapped - expected) < 500000);

    // Repeated drift refits must not introduce a timestamp step at the newest
    // device sample.  A physical device interval remains observable; only the
    // estimator intercept is continuity-anchored.
    // The model refits every 128 samples once valid.  Compare the old and new
    // map at the exact sample that triggers a refit; historical points may
    // legitimately move when the drift estimate changes.
    DeviceClockMapper refit_mapper(10.0, 10, 2000.0);
    for (int i = 0; i < 137; ++i) {
        const auto device = device_start + static_cast<std::int64_t>(i) * 2000000;
        const auto host = host_start + static_cast<std::int64_t>(i) * 4000000 +
            ((i % 13) * 1000);
        refit_mapper.add_sample(device, host);
    }
    const auto refit_device = device_start + 137LL * 2000000LL;
    const auto before_refit = refit_mapper.model().map(refit_device);
    refit_mapper.add_sample(
        refit_device,
        host_start + 137LL * 4000000LL + ((137 % 13) * 1000));
    const auto after_refit = refit_mapper.model().map(refit_device);
    assert(std::abs(after_refit - before_refit) <= 1);

    mapper.add_sample(device_start, host_start + 5000000000LL);
    assert(!mapper.locked());
    assert(mapper.state() == ClockState::Degraded);

    SlidingValues values(5);
    for (int i = 1; i <= 10; ++i) values.push(i);
    const auto stats = values.stats();
    assert(stats.count == 5);
    assert(stats.minimum == 6.0);
    assert(stats.maximum == 10.0);

    std::cout << "lidar timing tests passed\n";
    return 0;
}
