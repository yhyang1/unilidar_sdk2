/**********************************************************************
 Copyright (c) 2020-2024, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/

#pragma once

#define BOOST_BIND_NO_PLACEHOLDERS

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "lidar_timing.hpp"
#include "unitree_lidar_sdk_pcl.h"

class UnitreeLidarSDKNode : public rclcpp::Node
{
public:
    explicit UnitreeLidarSDKNode(
        const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    void timer_callback();
    void process_packet();
    void diagnostics_callback();

private:
    struct PointPacketTiming
    {
        std::uint32_t sequence{};
        std::int64_t device_ns{};
        std::int64_t host_ns{};
        double scan_period_seconds{};
    };

    static std::int64_t clock_ns(clockid_t clock);
    static std::int64_t device_time_ns(const TimeStamp &stamp);
    static rclcpp::Time ros_time(std::int64_t nanoseconds);
    static diagnostic_msgs::msg::KeyValue key_value(
        const std::string &key, const std::string &value);

    std::int64_t choose_timestamp(
        std::int64_t device_ns, std::int64_t host_fallback_ns);
    void observe_clock_pair(
        std::int64_t realtime_ns, std::int64_t monotonic_raw_ns);
    void update_sequence(
        std::uint32_t sequence, std::optional<std::uint32_t> &previous,
        std::uint64_t &gap_counter);
    void publish_time_reference(
        const rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr &publisher,
        std::int64_t host_ns, const TimeStamp &device_stamp,
        const std::string &source);
    void publish_static_transform();

    UnitreeLidarReader *lsdk_{};

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr
        pub_imu_temperature_;
    rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr
        pub_apd_temperature_;
    rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr
        pub_imu_time_reference_;
    rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr
        pub_cloud_time_reference_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
        pub_diagnostics_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr diagnostics_timer_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;

    int work_mode_{};
    int initialize_type_{};
    bool rotation_enable_{};
    int local_port_{};
    std::string local_ip_;
    int lidar_port_{};
    std::string lidar_ip_;
    std::string serial_port_;
    int baudrate_{};
    int cloud_scan_num_{};
    double range_min_{};
    double range_max_{};

    std::string cloud_frame_;
    std::string cloud_topic_;
    std::string imu_frame_;
    std::string imu_topic_;
    std::string imu_temperature_topic_;
    std::string apd_temperature_topic_;
    std::string imu_time_reference_topic_;
    std::string cloud_time_reference_topic_;
    std::string timing_diagnostics_topic_;

    unilidar_timing::TimestampMode timestamp_mode_{
        unilidar_timing::TimestampMode::Host};
    unilidar_timing::DeviceClockMapper clock_mapper_;
    std::int64_t timestamp_offset_ns_{};
    bool publish_time_reference_{true};
    std::int64_t host_clock_jump_threshold_ns_{50000000};
    int timing_sample_stride_{2};
    int max_parse_packets_per_timer_{8};
    std::uint64_t timing_sample_counter_{};
    std::optional<std::int64_t> previous_realtime_ns_;
    std::optional<std::int64_t> previous_monotonic_raw_ns_;
    std::optional<std::int64_t> previous_imu_stamp_ns_;
    std::optional<std::int64_t> previous_cloud_stamp_ns_;
    std::optional<std::uint32_t> previous_imu_sequence_;
    std::optional<std::uint32_t> previous_point_sequence_;
    std::optional<std::int64_t> previous_raw_imu_ns_;
    std::deque<PointPacketTiming> point_packet_timings_;
    std::deque<std::int64_t> recent_imu_stamps_;

    unilidar_timing::SlidingValues imu_age_us_{2500};
    unilidar_timing::SlidingValues cloud_start_age_us_{300};
    unilidar_timing::SlidingValues cloud_end_age_us_{300};
    unilidar_timing::SlidingValues cloud_duration_ms_{300};
    std::uint64_t imu_count_{};
    std::uint64_t point_packet_count_{};
    std::uint64_t cloud_count_{};
    std::uint64_t imu_sequence_gaps_{};
    std::uint64_t point_sequence_gaps_{};
    std::uint64_t raw_time_resets_{};
    std::uint64_t host_clock_jumps_{};
    std::uint64_t affine_fallbacks_{};
    std::uint64_t non_monotonic_rejections_{};
    std::uint64_t imu_non_monotonic_rejections_{};
    std::uint64_t cloud_non_monotonic_rejections_{};
    std::size_t last_cloud_imu_samples_{};
    bool last_cloud_has_imu_before_{};
    bool last_cloud_has_imu_after_{};
    std::chrono::steady_clock::time_point rate_epoch_{
        std::chrono::steady_clock::now()};
    std::chrono::steady_clock::time_point sequence_tracking_epoch_{
        std::chrono::steady_clock::now()};
    std::uint64_t rate_epoch_imu_count_{};
    std::uint64_t rate_epoch_point_count_{};
    std::uint64_t rate_epoch_cloud_count_{};
};

inline std::int64_t UnitreeLidarSDKNode::clock_ns(clockid_t clock)
{
    timespec value{};
    if (clock_gettime(clock, &value) != 0) {
        throw std::runtime_error("clock_gettime failed");
    }
    return static_cast<std::int64_t>(value.tv_sec) * 1000000000LL +
           value.tv_nsec;
}

inline std::int64_t UnitreeLidarSDKNode::device_time_ns(const TimeStamp &stamp)
{
    if (stamp.nsec >= 1000000000U) return 0;
    return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nsec;
}

inline rclcpp::Time UnitreeLidarSDKNode::ros_time(std::int64_t nanoseconds)
{
    return rclcpp::Time(nanoseconds, RCL_SYSTEM_TIME);
}

inline diagnostic_msgs::msg::KeyValue UnitreeLidarSDKNode::key_value(
    const std::string &key, const std::string &value)
{
    diagnostic_msgs::msg::KeyValue result;
    result.key = key;
    result.value = value;
    return result;
}

inline UnitreeLidarSDKNode::UnitreeLidarSDKNode(
    const rclcpp::NodeOptions &options)
    : Node("unitree_lidar_sdk_node", options)
{
    declare_parameter<int>("initialize_type", 2);
    declare_parameter<int>("work_mode", 0);
    declare_parameter<bool>("rotation_enable", true);
    declare_parameter<bool>("use_system_timestamp", true);
    declare_parameter<std::string>("timestamp_mode", "");
    declare_parameter<std::int64_t>("timestamp_offset_ns", 0);
    declare_parameter<bool>("publish_time_reference", true);
    declare_parameter<double>("timing_window_sec", 10.0);
    declare_parameter<int>("timing_min_samples", 500);
    declare_parameter<int>("timing_sample_stride", 2);
    declare_parameter<int>("max_parse_packets_per_timer", 8);
    declare_parameter<int>("timing_diagnostics_period_ms", 1000);
    declare_parameter<int>("host_clock_jump_threshold_ms", 50);
    declare_parameter<double>("range_min", 0.0);
    declare_parameter<double>("range_max", 50.0);
    declare_parameter<int>("cloud_scan_num", 18);

    declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    declare_parameter<int>("baudrate", 4000000);
    declare_parameter<int>("lidar_port", 6101);
    declare_parameter<std::string>("lidar_ip", "192.168.1.62");
    declare_parameter<int>("local_port", 6201);
    declare_parameter<std::string>("local_ip", "192.168.1.2");

    declare_parameter<std::string>("cloud_frame", "unilidar_lidar");
    declare_parameter<std::string>("cloud_topic", "unilidar/cloud");
    declare_parameter<std::string>("imu_frame", "unilidar_imu");
    declare_parameter<std::string>("imu_topic", "unilidar/imu");
    declare_parameter<std::string>(
        "imu_temperature_topic", "unilidar/imu_temperature");
    declare_parameter<std::string>(
        "apd_temperature_topic", "unilidar/apd_temperature");
    declare_parameter<std::string>(
        "imu_time_reference_topic", "unilidar/imu/time_reference");
    declare_parameter<std::string>(
        "cloud_time_reference_topic", "unilidar/cloud/time_reference");
    declare_parameter<std::string>(
        "timing_diagnostics_topic", "unilidar/timing_diagnostics");

    work_mode_ = get_parameter("work_mode").as_int();
    rotation_enable_ = get_parameter("rotation_enable").as_bool();
    initialize_type_ = get_parameter("initialize_type").as_int();
    serial_port_ = get_parameter("serial_port").as_string();
    baudrate_ = get_parameter("baudrate").as_int();
    lidar_port_ = get_parameter("lidar_port").as_int();
    lidar_ip_ = get_parameter("lidar_ip").as_string();
    local_port_ = get_parameter("local_port").as_int();
    local_ip_ = get_parameter("local_ip").as_string();
    cloud_scan_num_ = get_parameter("cloud_scan_num").as_int();
    range_max_ = get_parameter("range_max").as_double();
    range_min_ = get_parameter("range_min").as_double();

    cloud_frame_ = get_parameter("cloud_frame").as_string();
    cloud_topic_ = get_parameter("cloud_topic").as_string();
    imu_frame_ = get_parameter("imu_frame").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();
    imu_temperature_topic_ =
        get_parameter("imu_temperature_topic").as_string();
    apd_temperature_topic_ =
        get_parameter("apd_temperature_topic").as_string();
    imu_time_reference_topic_ =
        get_parameter("imu_time_reference_topic").as_string();
    cloud_time_reference_topic_ =
        get_parameter("cloud_time_reference_topic").as_string();
    timing_diagnostics_topic_ =
        get_parameter("timing_diagnostics_topic").as_string();

    const auto requested_mode = get_parameter("timestamp_mode").as_string();
    if (requested_mode.empty()) {
        timestamp_mode_ = get_parameter("use_system_timestamp").as_bool()
                              ? unilidar_timing::TimestampMode::Host
                              : unilidar_timing::TimestampMode::DeviceRaw;
        RCLCPP_WARN(
            get_logger(),
            "use_system_timestamp is deprecated; effective timestamp_mode=%s",
            unilidar_timing::to_string(timestamp_mode_));
    } else {
        timestamp_mode_ = unilidar_timing::parse_timestamp_mode(requested_mode);
    }
    timestamp_offset_ns_ = get_parameter("timestamp_offset_ns").as_int();
    publish_time_reference_ = get_parameter("publish_time_reference").as_bool();
    host_clock_jump_threshold_ns_ =
        static_cast<std::int64_t>(
            get_parameter("host_clock_jump_threshold_ms").as_int()) *
        1000000LL;
    timing_sample_stride_ = std::max<std::int64_t>(
        1, get_parameter("timing_sample_stride").as_int());
    max_parse_packets_per_timer_ = std::max<std::int64_t>(
        1, get_parameter("max_parse_packets_per_timer").as_int());
    clock_mapper_ = unilidar_timing::DeviceClockMapper(
        get_parameter("timing_window_sec").as_double(),
        static_cast<std::size_t>(
            std::max<std::int64_t>(
                10, get_parameter("timing_min_samples").as_int())),
        5000.0);

    if (cloud_scan_num_ <= 0 || cloud_scan_num_ > 300) {
        throw std::invalid_argument("cloud_scan_num must be in 1..300");
    }

    lsdk_ = createUnitreeLidarReader();
    int initialization_result = -1;
    // Always preserve the device timestamp. The ROS layer owns normalization.
    if (initialize_type_ == 1) {
        initialization_result = lsdk_->initializeSerial(
            serial_port_, baudrate_, cloud_scan_num_, false,
            range_min_, range_max_);
    } else if (initialize_type_ == 2) {
        initialization_result = lsdk_->initializeUDP(
            lidar_port_, lidar_ip_, local_port_, local_ip_,
            cloud_scan_num_, false, range_min_, range_max_);
    } else {
        throw std::invalid_argument("initialize_type must be 1 or 2");
    }
    if (initialization_result != 0) {
        throw std::runtime_error("Unitree lidar initialization failed");
    }

    RCLCPP_INFO(
        get_logger(),
        "Unitree LiDAR %s:%d -> %s:%d, timestamp_mode=%s, "
        "cloud_scan_num=%d, rotation_enable=%s",
        lidar_ip_.c_str(), lidar_port_, local_ip_.c_str(), local_port_,
        unilidar_timing::to_string(timestamp_mode_), cloud_scan_num_,
        rotation_enable_ ? "true" : "false");

    lsdk_->setLidarWorkMode(work_mode_);
    if (rotation_enable_) {
        lsdk_->startLidarRotation();
    } else {
        lsdk_->startLidarRotation();
        std::this_thread::sleep_for(std::chrono::seconds(2));
        lsdk_->stopLidarRotation();
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));

    broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
    static_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(*this);
    pub_cloud_ =
        create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic_, 10);
    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 10);
    pub_imu_temperature_ =
        create_publisher<sensor_msgs::msg::Temperature>(
            imu_temperature_topic_, 10);
    pub_apd_temperature_ =
        create_publisher<sensor_msgs::msg::Temperature>(
            apd_temperature_topic_, 10);
    pub_imu_time_reference_ =
        create_publisher<sensor_msgs::msg::TimeReference>(
            imu_time_reference_topic_, rclcpp::SensorDataQoS());
    pub_cloud_time_reference_ =
        create_publisher<sensor_msgs::msg::TimeReference>(
            cloud_time_reference_topic_, rclcpp::SensorDataQoS());
    pub_diagnostics_ =
        create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            timing_diagnostics_topic_, 10);

    publish_static_transform();
    timer_ = create_wall_timer(
        std::chrono::milliseconds(1),
        std::bind(&UnitreeLidarSDKNode::timer_callback, this));
    diagnostics_timer_ = create_wall_timer(
        std::chrono::milliseconds(
            std::max<std::int64_t>(
                100, get_parameter("timing_diagnostics_period_ms").as_int())),
        std::bind(&UnitreeLidarSDKNode::diagnostics_callback, this));
    sequence_tracking_epoch_ =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
}

inline void UnitreeLidarSDKNode::observe_clock_pair(
    std::int64_t realtime_ns, std::int64_t monotonic_raw_ns)
{
    if (previous_realtime_ns_ && previous_monotonic_raw_ns_) {
        const auto realtime_delta = realtime_ns - *previous_realtime_ns_;
        const auto monotonic_delta =
            monotonic_raw_ns - *previous_monotonic_raw_ns_;
        if (std::llabs(realtime_delta - monotonic_delta) >
            host_clock_jump_threshold_ns_) {
            ++host_clock_jumps_;
            clock_mapper_.reset(unilidar_timing::ClockState::Degraded);
            RCLCPP_WARN(
                get_logger(),
                "host realtime clock jump detected: realtime-monotonic delta=%ld ns",
                static_cast<long>(realtime_delta - monotonic_delta));
        }
    }
    previous_realtime_ns_ = realtime_ns;
    previous_monotonic_raw_ns_ = monotonic_raw_ns;
}

inline std::int64_t UnitreeLidarSDKNode::choose_timestamp(
    std::int64_t device_ns, std::int64_t host_fallback_ns)
{
    std::int64_t selected = host_fallback_ns;
    if (timestamp_mode_ == unilidar_timing::TimestampMode::DeviceRaw) {
        selected = device_ns;
    } else if (
        timestamp_mode_ == unilidar_timing::TimestampMode::DeviceAffine) {
        if (clock_mapper_.locked()) {
            const auto candidate = clock_mapper_.model().map(device_ns);
            if (std::llabs(candidate - host_fallback_ns) <= 10000000LL) {
                selected = candidate;
            } else {
                ++affine_fallbacks_;
            }
        } else {
            ++affine_fallbacks_;
        }
    }
    return selected + timestamp_offset_ns_;
}

inline void UnitreeLidarSDKNode::update_sequence(
    std::uint32_t sequence, std::optional<std::uint32_t> &previous,
    std::uint64_t &gap_counter)
{
    if (std::chrono::steady_clock::now() < sequence_tracking_epoch_) {
        previous = sequence;
        return;
    }
    if (previous) {
        const auto delta = (sequence - *previous) & 0x3ffU;
        if (delta > 1U && delta < 512U) gap_counter += delta - 1U;
    }
    previous = sequence;
}

inline void UnitreeLidarSDKNode::publish_time_reference(
    const rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr &publisher,
    std::int64_t host_ns, const TimeStamp &device_stamp,
    const std::string &source)
{
    if (!publish_time_reference_) return;
    sensor_msgs::msg::TimeReference message;
    message.header.stamp = ros_time(host_ns);
    message.time_ref.sec = static_cast<std::int32_t>(device_stamp.sec);
    message.time_ref.nanosec = device_stamp.nsec;
    message.source = source;
    publisher->publish(message);
}

inline void UnitreeLidarSDKNode::publish_static_transform()
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = ros_time(clock_ns(CLOCK_REALTIME));
    transform.header.frame_id = imu_frame_;
    transform.child_frame_id = cloud_frame_;
    transform.transform.translation.x = 0.007698;
    transform.transform.translation.y = 0.014655;
    transform.transform.translation.z = -0.00667;
    transform.transform.rotation.w = 1.0;
    static_broadcaster_->sendTransform(transform);
}

inline void UnitreeLidarSDKNode::timer_callback()
{
    // The vendor SDK queues UDP packets internally.  A 1 ms ROS timer can be
    // delayed for several milliseconds by other callbacks; drain a bounded
    // batch so one delayed tick cannot turn into an SDK queue overrun.  The
    // bound prevents a continuously busy LiDAR stream from starving ROS work.
    for (int index = 0; index < max_parse_packets_per_timer_; ++index) {
        process_packet();
    }
}

inline void UnitreeLidarSDKNode::process_packet()
{
    static pcl::PointCloud<PointType>::Ptr cloud_out(
        new pcl::PointCloud<PointType>());

    const int result = lsdk_->runParse();
    if (result == 0) return;
    const auto host_ns = clock_ns(CLOCK_REALTIME);
    const auto monotonic_raw_ns = clock_ns(CLOCK_MONOTONIC_RAW);
    observe_clock_pair(host_ns, monotonic_raw_ns);

    if (result == LIDAR_IMU_DATA_PACKET_TYPE) {
        LidarImuData imu{};
        if (!lsdk_->getImuData(imu)) return;
        const auto raw_ns = device_time_ns(imu.info.stamp);
        if (previous_raw_imu_ns_ && raw_ns <= *previous_raw_imu_ns_) {
            ++raw_time_resets_;
        }
        previous_raw_imu_ns_ = raw_ns;
        if ((timing_sample_counter_++ %
             static_cast<std::uint64_t>(timing_sample_stride_)) == 0U) {
            clock_mapper_.add_sample(raw_ns, host_ns);
        }
        auto stamp_ns = choose_timestamp(raw_ns, host_ns);
        if (previous_imu_stamp_ns_ && stamp_ns <= *previous_imu_stamp_ns_) {
            ++non_monotonic_rejections_;
            ++imu_non_monotonic_rejections_;
            stamp_ns = host_ns + timestamp_offset_ns_;
        }
        previous_imu_stamp_ns_ = stamp_ns;
        update_sequence(
            imu.info.seq, previous_imu_sequence_, imu_sequence_gaps_);
        ++imu_count_;
        recent_imu_stamps_.push_back(stamp_ns);
        while (!recent_imu_stamps_.empty() &&
               stamp_ns - recent_imu_stamps_.front() > 2000000000LL) {
            recent_imu_stamps_.pop_front();
        }
        imu_age_us_.push(
            static_cast<double>(host_ns + timestamp_offset_ns_ - stamp_ns) /
            1000.0);

        sensor_msgs::msg::Imu message;
        message.header.frame_id = imu_frame_;
        message.header.stamp = ros_time(stamp_ns);
        message.orientation.w = imu.quaternion[0];
        message.orientation.x = imu.quaternion[1];
        message.orientation.y = imu.quaternion[2];
        message.orientation.z = imu.quaternion[3];
        message.angular_velocity.x = imu.angular_velocity[0];
        message.angular_velocity.y = imu.angular_velocity[1];
        message.angular_velocity.z = imu.angular_velocity[2];
        message.linear_acceleration.x = imu.linear_acceleration[0];
        message.linear_acceleration.y = imu.linear_acceleration[1];
        message.linear_acceleration.z = imu.linear_acceleration[2];
        pub_imu_->publish(message);
        publish_time_reference(
            pub_imu_time_reference_, host_ns, imu.info.stamp,
            "unitree_l2_imu_device_clock");

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = ros_time(stamp_ns);
        transform.header.frame_id = imu_frame_ + "_initial";
        transform.child_frame_id = imu_frame_;
        transform.transform.rotation.x = imu.quaternion[1];
        transform.transform.rotation.y = imu.quaternion[2];
        transform.transform.rotation.z = imu.quaternion[3];
        transform.transform.rotation.w = imu.quaternion[0];
        broadcaster_->sendTransform(transform);
        return;
    }

    if (result != LIDAR_POINT_DATA_PACKET_TYPE) return;
    const LidarPointDataPacket &packet = lsdk_->getLidarPointDataPacket();
    const auto packet_device_ns = device_time_ns(packet.data.info.stamp);
    update_sequence(
        packet.data.info.seq, previous_point_sequence_, point_sequence_gaps_);
    ++point_packet_count_;
    point_packet_timings_.push_back({
        packet.data.info.seq, packet_device_ns, host_ns,
        static_cast<double>(packet.data.scan_period)});
    while (point_packet_timings_.size() >
           static_cast<std::size_t>(cloud_scan_num_ * 3)) {
        point_packet_timings_.pop_front();
    }

    PointCloudUnitree cloud;
    if (!lsdk_->getPointCloud(cloud) || cloud.points.empty()) return;
    ++cloud_count_;
    auto raw_cloud_ns = static_cast<std::int64_t>(
        std::llround(cloud.stamp * 1.0e9));
    double maximum_point_time = 0.0;

    std::int64_t host_cloud_start_ns = host_ns -
        static_cast<std::int64_t>(packet.data.scan_period * cloud_scan_num_ *
                                  1.0e9);
    if (point_packet_timings_.size() >=
        static_cast<std::size_t>(cloud_scan_num_)) {
        const auto first_index =
            point_packet_timings_.size() - cloud_scan_num_;
        const auto &first = point_packet_timings_[first_index];
        raw_cloud_ns = first.device_ns;
        host_cloud_start_ns = first.host_ns -
            static_cast<std::int64_t>(first.scan_period_seconds * 1.0e9);

        // With raw device timestamps the vendor SDK also accumulates point.time
        // on the half-rate device clock. Reinsert the physical scan-period gaps
        // between packets while preserving each point's intra-scan offset.
        std::vector<std::int64_t> device_offsets;
        std::vector<double> physical_offsets;
        device_offsets.reserve(cloud_scan_num_);
        physical_offsets.reserve(cloud_scan_num_);
        double physical_offset = 0.0;
        for (int i = 0; i < cloud_scan_num_; ++i) {
            const auto &timing = point_packet_timings_[first_index + i];
            device_offsets.push_back(timing.device_ns - first.device_ns);
            physical_offsets.push_back(physical_offset);
            physical_offset += timing.scan_period_seconds;
        }
        for (auto &point : cloud.points) {
            const auto raw_relative_ns = static_cast<std::int64_t>(
                std::llround(static_cast<double>(point.time) * 1.0e9));
            auto upper = std::upper_bound(
                device_offsets.begin(), device_offsets.end(), raw_relative_ns);
            const auto packet_index = upper == device_offsets.begin()
                ? std::size_t{0}
                : static_cast<std::size_t>(
                      std::distance(device_offsets.begin(), upper) - 1);
            const double intra_scan =
                static_cast<double>(
                    raw_relative_ns - device_offsets[packet_index]) /
                1.0e9;
            point.time = static_cast<float>(
                physical_offsets[packet_index] + std::max(0.0, intra_scan));
            maximum_point_time =
                std::max(maximum_point_time, static_cast<double>(point.time));
        }
    } else {
        for (const auto &point : cloud.points) {
            maximum_point_time =
                std::max(maximum_point_time, static_cast<double>(point.time));
        }
    }
    auto cloud_stamp_ns = choose_timestamp(
        raw_cloud_ns, host_cloud_start_ns);
    if (previous_cloud_stamp_ns_ &&
        cloud_stamp_ns <= *previous_cloud_stamp_ns_) {
        ++non_monotonic_rejections_;
        ++cloud_non_monotonic_rejections_;
        cloud_stamp_ns = host_cloud_start_ns + timestamp_offset_ns_;
    }
    previous_cloud_stamp_ns_ = cloud_stamp_ns;
    const auto cloud_end_ns = cloud_stamp_ns +
        static_cast<std::int64_t>(maximum_point_time * 1.0e9);
    cloud_start_age_us_.push(
        static_cast<double>(host_ns + timestamp_offset_ns_ - cloud_stamp_ns) /
        1000.0);
    cloud_end_age_us_.push(
        static_cast<double>(host_ns + timestamp_offset_ns_ - cloud_end_ns) /
        1000.0);
    cloud_duration_ms_.push(maximum_point_time * 1000.0);

    last_cloud_imu_samples_ = 0;
    last_cloud_has_imu_before_ = false;
    last_cloud_has_imu_after_ = false;
    for (const auto imu_stamp : recent_imu_stamps_) {
        if (imu_stamp <= cloud_stamp_ns) last_cloud_has_imu_before_ = true;
        if (imu_stamp >= cloud_end_ns) last_cloud_has_imu_after_ = true;
        if (imu_stamp >= cloud_stamp_ns && imu_stamp <= cloud_end_ns) {
            ++last_cloud_imu_samples_;
        }
    }

    const auto packet_stamp_ns =
        choose_timestamp(packet_device_ns, host_ns);
    sensor_msgs::msg::Temperature imu_temperature;
    imu_temperature.header.frame_id = imu_frame_;
    imu_temperature.header.stamp = ros_time(packet_stamp_ns);
    imu_temperature.temperature = packet.data.state.imu_temperature;
    pub_imu_temperature_->publish(imu_temperature);

    sensor_msgs::msg::Temperature apd_temperature;
    apd_temperature.header.frame_id = cloud_frame_;
    apd_temperature.header.stamp = ros_time(packet_stamp_ns);
    apd_temperature.temperature = packet.data.state.apd_temperature;
    pub_apd_temperature_->publish(apd_temperature);

    transformUnitreeCloudToPCL(cloud, cloud_out);
    sensor_msgs::msg::PointCloud2 cloud_message;
    pcl::toROSMsg(*cloud_out, cloud_message);
    cloud_message.header.frame_id = cloud_frame_;
    cloud_message.header.stamp = ros_time(cloud_stamp_ns);
    pub_cloud_->publish(cloud_message);

    TimeStamp raw_cloud_stamp{};
    raw_cloud_stamp.sec =
        static_cast<std::uint32_t>(raw_cloud_ns / 1000000000LL);
    raw_cloud_stamp.nsec =
        static_cast<std::uint32_t>(raw_cloud_ns % 1000000000LL);
    publish_time_reference(
        pub_cloud_time_reference_, host_cloud_start_ns, raw_cloud_stamp,
        "unitree_l2_cloud_device_clock");
}

inline void UnitreeLidarSDKNode::diagnostics_callback()
{
    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
        std::chrono::duration<double>(now - rate_epoch_).count();
    if (elapsed <= 0.0) return;
    const double imu_rate =
        static_cast<double>(imu_count_ - rate_epoch_imu_count_) / elapsed;
    const double point_rate =
        static_cast<double>(point_packet_count_ - rate_epoch_point_count_) /
        elapsed;
    const double cloud_rate =
        static_cast<double>(cloud_count_ - rate_epoch_cloud_count_) / elapsed;
    rate_epoch_ = now;
    rate_epoch_imu_count_ = imu_count_;
    rate_epoch_point_count_ = point_packet_count_;
    rate_epoch_cloud_count_ = cloud_count_;

    const auto imu_age = imu_age_us_.stats();
    const auto cloud_start_age = cloud_start_age_us_.stats();
    const auto cloud_end_age = cloud_end_age_us_.stats();
    const auto cloud_duration = cloud_duration_ms_.stats();
    const auto &model = clock_mapper_.model();

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = ros_time(clock_ns(CLOCK_REALTIME));
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "unilidar_timestamp";
    status.hardware_id = lidar_ip_;
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = "timestamp healthy";
    if (timestamp_mode_ == unilidar_timing::TimestampMode::DeviceRaw) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "raw device clock is not host synchronized";
    } else if (
        timestamp_mode_ == unilidar_timing::TimestampMode::DeviceAffine &&
        !clock_mapper_.locked()) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "device clock model is not locked; using host fallback";
    }
    if (host_clock_jumps_ > 0 || non_monotonic_rejections_ > 0) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "clock jump or non-monotonic timestamp detected";
    }

    const auto add_number = [&](const std::string &key, auto value) {
        std::ostringstream text;
        text << value;
        status.values.push_back(key_value(key, text.str()));
    };
    status.values.push_back(key_value(
        "timestamp_mode", unilidar_timing::to_string(timestamp_mode_)));
    status.values.push_back(key_value(
        "clock_state", unilidar_timing::to_string(clock_mapper_.state())));
    add_number("clock_scale", model.scale);
    add_number("device_per_host", model.valid ? 1.0 / model.scale : 0.0);
    add_number("clock_offset_ns", static_cast<double>(model.offset_ns));
    add_number("clock_samples", model.samples);
    add_number("clock_residual_median_us", model.residual_us.median);
    add_number("clock_residual_p95_us", model.residual_us.p95);
    add_number("clock_residual_p99_us", model.residual_us.p99);
    add_number("imu_rate_hz", imu_rate);
    add_number("point_packet_rate_hz", point_rate);
    add_number("cloud_rate_hz", cloud_rate);
    add_number("imu_age_median_us", imu_age.median);
    add_number("imu_age_p99_us", imu_age.p99);
    add_number("cloud_start_age_median_us", cloud_start_age.median);
    add_number("cloud_start_age_p99_us", cloud_start_age.p99);
    add_number("cloud_end_age_median_us", cloud_end_age.median);
    add_number("cloud_end_age_p99_us", cloud_end_age.p99);
    add_number("cloud_duration_median_ms", cloud_duration.median);
    add_number("imu_sequence_gaps", imu_sequence_gaps_);
    add_number("point_sequence_gaps", point_sequence_gaps_);
    add_number("raw_time_resets", raw_time_resets_);
    add_number("host_clock_jumps", host_clock_jumps_);
    add_number("affine_fallbacks", affine_fallbacks_);
    add_number("non_monotonic_rejections", non_monotonic_rejections_);
    add_number(
        "imu_non_monotonic_rejections", imu_non_monotonic_rejections_);
    add_number(
        "cloud_non_monotonic_rejections", cloud_non_monotonic_rejections_);
    add_number("last_cloud_imu_samples", last_cloud_imu_samples_);
    add_number(
        "last_cloud_has_imu_before", last_cloud_has_imu_before_ ? 1 : 0);
    add_number(
        "last_cloud_has_imu_after", last_cloud_has_imu_after_ ? 1 : 0);
    array.status.push_back(std::move(status));
    pub_diagnostics_->publish(array);
}
