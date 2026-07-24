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

    const auto mapped = mapper.model().map(device_start + 1000LL * 2000000LL);
    const auto expected = host_start + 1000LL * 4000000LL;
    assert(std::abs(mapped - expected) < 500000);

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
