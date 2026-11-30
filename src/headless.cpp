#include "fast_lio/headless.hpp"

#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/bag_metadata.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <rosidl_runtime_cpp/traits.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#ifdef FASTLIO_HEADLESS
#include "fast_lio/bootstrap_motion.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#endif

namespace fast_lio::headless
{
namespace
{

constexpr char kPathTopic[] = "/path";
constexpr char kRegisteredCloudTopic[] = "/cloud_registered";
constexpr char kTfTopic[] = "/tf";
constexpr char kTfStaticTopic[] = "/tf_static";
constexpr char kCdrFormat[] = "cdr";
#ifdef FASTLIO_HEADLESS
constexpr char kVehicleTwistTopic[] = "/vehicle/twist";
#endif

std::string require_option_value(int argc, char ** argv, int & index, const std::string & option)
{
  if (index + 1 >= argc || std::string(argv[index + 1]).empty()) {
    throw std::invalid_argument("missing value for " + option);
  }
  return argv[++index];
}

void assign_once(std::string & destination, std::string value, const std::string & option)
{
  if (!destination.empty()) {
    throw std::invalid_argument(option + " was specified more than once");
  }
  if (value.empty()) {
    throw std::invalid_argument("empty value for " + option);
  }
  destination = std::move(value);
}

bool split_assignment(
  const std::string & argument, const std::string & option, std::string & value)
{
  const std::string prefix = option + "=";
  if (argument.rfind(prefix, 0) != 0) {
    return false;
  }
  value = argument.substr(prefix.size());
  return true;
}

std::filesystem::path normalized_path(const std::filesystem::path & path)
{
  std::error_code error;
  auto normalized = std::filesystem::weakly_canonical(path, error);
  if (!error) {
    return normalized;
  }
  error.clear();
  normalized = std::filesystem::absolute(path, error);
  if (error) {
    throw std::runtime_error(
            "could not resolve path '" + path.string() + "': " + error.message());
  }
  return normalized.lexically_normal();
}

void validate_paths(const Options & options)
{
  const std::filesystem::path input(options.input_uri);
  const std::filesystem::path output(options.output_uri);
  const std::filesystem::path config(options.config_path);

  std::error_code error;
  const auto input_status = std::filesystem::status(input, error);
  if (error || !std::filesystem::exists(input_status)) {
    throw std::runtime_error("input bag does not exist: " + input.string());
  }
  if (!std::filesystem::is_regular_file(input_status) &&
    !std::filesystem::is_directory(input_status))
  {
    throw std::runtime_error("input bag is not a file or directory: " + input.string());
  }

  error.clear();
  const auto output_status = std::filesystem::symlink_status(output, error);
  if (error && error != std::errc::no_such_file_or_directory) {
    throw std::runtime_error(
            "could not inspect output URI '" + output.string() + "': " + error.message());
  }
  if (!error && output_status.type() != std::filesystem::file_type::not_found) {
    throw std::runtime_error("output URI already exists: " + output.string());
  }

  if (normalized_path(input) == normalized_path(output)) {
    throw std::runtime_error("input and output URIs must be different");
  }

  auto output_parent = normalized_path(output).parent_path();
  error.clear();
  if (!std::filesystem::is_directory(output_parent, error) || error) {
    throw std::runtime_error(
            "output parent directory does not exist: " + output_parent.string());
  }

  error.clear();
  const auto config_status = std::filesystem::status(config, error);
  if (error || !std::filesystem::is_regular_file(config_status)) {
    throw std::runtime_error("config file does not exist: " + config.string());
  }
}

template<typename MessageT>
typename MessageT::UniquePtr deserialize_copy(
  const rosbag2_storage::SerializedBagMessage & source)
{
  if (!source.serialized_data) {
    throw std::runtime_error(
            "record on '" + source.topic_name + "' has no serialized payload");
  }

  // This constructor makes an owning copy. The reader-owned buffer is therefore never lent to
  // a deserializer or to FAST-LIO, and the exact object passed to Writer::write stays untouched.
  rclcpp::SerializedMessage serialized_copy(*source.serialized_data);
  auto message = std::make_unique<MessageT>();
  rclcpp::Serialization<MessageT> serializer;
  try {
    serializer.deserialize_message(&serialized_copy, message.get());
  } catch (const std::exception & error) {
    throw std::runtime_error(
            "could not deserialize '" + source.topic_name + "' at bag timestamp " +
            std::to_string(source.time_stamp) + ": " + error.what());
  }
  return message;
}

template<typename MessageT>
void write_generated(
  rosbag2_cpp::Writer & writer, const MessageT & message, const std::string & topic,
  rcutils_time_point_value_t timestamp)
{
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<MessageT> serializer;
  serializer.serialize_message(&message, serialized.get());
  writer.write(
    serialized, topic, rosidl_generator_traits::name<MessageT>(),
    rclcpp::Time(timestamp, RCL_ROS_TIME));
}

std::string serialize_qos(const rclcpp::QoS & qos)
{
  const auto & profile = qos.get_rmw_qos_profile();
  std::ostringstream stream;
  stream << "- history: " << static_cast<int>(profile.history) << "\n"
         << "  depth: " << profile.depth << "\n"
         << "  reliability: " << static_cast<int>(profile.reliability) << "\n"
         << "  durability: " << static_cast<int>(profile.durability) << "\n"
         << "  deadline:\n"
         << "    sec: " << profile.deadline.sec << "\n"
         << "    nsec: " << profile.deadline.nsec << "\n"
         << "  lifespan:\n"
         << "    sec: " << profile.lifespan.sec << "\n"
         << "    nsec: " << profile.lifespan.nsec << "\n"
         << "  liveliness: " << static_cast<int>(profile.liveliness) << "\n"
         << "  liveliness_lease_duration:\n"
         << "    sec: " << profile.liveliness_lease_duration.sec << "\n"
         << "    nsec: " << profile.liveliness_lease_duration.nsec << "\n"
         << "  avoid_ros_namespace_conventions: "
         << (profile.avoid_ros_namespace_conventions ? "true" : "false") << "\n";
  return stream.str();
}

rosbag2_storage::TopicMetadata make_topic(
  const std::string & name, const std::string & type, const rclcpp::QoS & qos)
{
  rosbag2_storage::TopicMetadata metadata;
  metadata.name = name;
  metadata.type = type;
  metadata.serialization_format = kCdrFormat;
  metadata.offered_qos_profiles = serialize_qos(qos);
  return metadata;
}

void require_topic_type(
  const std::unordered_map<std::string, rosbag2_storage::TopicMetadata> & topics,
  const std::string & topic, const std::string & expected_type)
{
  const auto found = topics.find(topic);
  if (found == topics.end()) {
    throw std::runtime_error("required input topic is missing: " + topic);
  }
  if (found->second.type != expected_type) {
    throw std::runtime_error(
            "topic '" + topic + "' has type '" + found->second.type +
            "', expected '" + expected_type + "'");
  }
  if (found->second.serialization_format != kCdrFormat) {
    throw std::runtime_error(
            "topic '" + topic + "' uses serialization format '" +
            found->second.serialization_format + "', expected 'cdr'");
  }
}

void require_generated_tf_compatibility(
  const std::unordered_map<std::string, rosbag2_storage::TopicMetadata> & topics,
  const std::string & topic)
{
  const auto found = topics.find(topic);
  if (found == topics.end()) {
    return;
  }
  const std::string tf_type = rosidl_generator_traits::name<tf2_msgs::msg::TFMessage>();
  if (found->second.type != tf_type || found->second.serialization_format != kCdrFormat) {
    throw std::runtime_error(
            "cannot append generated transforms to '" + topic + "' (found type '" +
            found->second.type + "' and serialization format '" +
            found->second.serialization_format + "')");
  }
}

bool stamp_is_zero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0U;
}

#ifdef FASTLIO_HEADLESS
double stamp_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + stamp.nanosec * 1e-9;
}

std::optional<BodyMotion> motion_at_imu(
  const tf2::BufferCore & static_tf, const std::string & imu_frame,
  const geometry_msgs::msg::TwistStamped & message)
{
  const auto & linear = message.twist.linear;
  const auto & angular = message.twist.angular;
  tf2::Quaternion rotation(0.0, 0.0, 0.0, 1.0);
  tf2::Vector3 translation(0.0, 0.0, 0.0);
  if (message.header.frame_id != imu_frame) {
    const auto imu_from_twist = static_tf.lookupTransform(
      imu_frame, message.header.frame_id, tf2::TimePointZero);
    const auto & q = imu_from_twist.transform.rotation;
    const auto & t = imu_from_twist.transform.translation;
    rotation = tf2::Quaternion(q.x, q.y, q.z, q.w);
    translation = tf2::Vector3(t.x, t.y, t.z);
  }
  if (!std::isfinite(rotation.length2()) || rotation.length2() <= 1e-12 ||
    !std::isfinite(translation.x()) || !std::isfinite(translation.y()) ||
    !std::isfinite(translation.z()))
  {
    return std::nullopt;
  }
  rotation.normalize();
  const auto omega_imu = tf2::quatRotate(
    rotation, tf2::Vector3(angular.x, angular.y, angular.z));
  const auto velocity_imu = tf2::quatRotate(
    rotation, tf2::Vector3(linear.x, linear.y, linear.z)) - omega_imu.cross(translation);
  return BodyMotion{
    stamp_seconds(message.header.stamp),
    Eigen::Vector3d(velocity_imu.x(), velocity_imu.y(), velocity_imu.z()),
    Eigen::Vector3d(omega_imu.x(), omega_imu.y(), omega_imu.z())};
}

BootstrapPose output_pose(const SlamResult & result)
{
  const auto & t = result.map_to_body.transform.translation;
  const auto & q = result.map_to_body.transform.rotation;
  return {
    stamp_seconds(result.map_to_body.header.stamp),
    Eigen::Vector3d(t.x, t.y, t.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z)};
}

struct QueuedBootstrap
{
  SlamResult result;
  rcutils_time_point_value_t record_time;
};

std::size_t deskew_startup(
  std::vector<QueuedBootstrap> & pending, const std::vector<BodyMotion> & motion,
  const SlamResult * anchor)
{
  if (pending.empty()) {
    return 0;
  }
  const auto path = anchor ? bootstrap_trajectory(
    motion, pending.front().result.raw_scan_start_sec, output_pose(*anchor)) : std::nullopt;
  if (!path) {
    std::cerr << "Warning: startup deskew not applied: missing trustworthy vehicle twist "
              << "coverage or deskewed anchor for " << pending.size() << " scan(s)\n";
    return 0;
  }
  if (path->empty()) {
    std::cout << "Startup deskew: stationary vehicle; leaving bootstrap scans unchanged\n";
    return 0;
  }

  // Validate the entire prefix before rewriting anything. Float curvature and
  // ROS epoch stamps can differ by sub-microseconds at a scan boundary.
  constexpr double time_roundoff = 2e-6;
  double previous_end = path->front().stamp;
  for (const auto & item : pending) {
    const auto & scan = item.result;
    const auto pose = output_pose(scan);
    if (!(pose.stamp > previous_end && pose.stamp <= path->back().stamp) ||
      !pose.position.allFinite() || !pose.rotation.coeffs().allFinite() ||
      std::abs(pose.rotation.norm() - 1.0) > 1e-6 ||
      !std::isfinite(scan.raw_scan_start_sec) ||
      scan.raw_scan_start_sec < path->front().stamp ||
      scan.raw_scan_start_sec >= pose.stamp ||
      scan.raw_point_offsets_ms.size() !=
      static_cast<std::size_t>(scan.registered_cloud.width) * scan.registered_cloud.height ||
      std::any_of(
        scan.raw_point_offsets_ms.begin(), scan.raw_point_offsets_ms.end(),
        [&](float offset) {
          return !std::isfinite(offset) || offset < 0 ||
                 scan.raw_scan_start_sec + offset * 1e-3 > pose.stamp + time_roundoff;
        }))
    {
      std::cerr << "Warning: startup deskew not applied: invalid bootstrap scan timing/pose\n";
      return 0;
    }
    previous_end = pose.stamp;
  }

  for (auto & item : pending) {
    auto & scan = item.result;
    const auto original_pose = output_pose(scan);
    const auto end_pose = interpolate_bootstrap_pose(*path, original_pose.stamp);
    auto & t = scan.map_to_body.transform.translation;
    auto & q = scan.map_to_body.transform.rotation;
    t.x = scan.pose.pose.position.x = end_pose.position.x();
    t.y = scan.pose.pose.position.y = end_pose.position.y();
    t.z = scan.pose.pose.position.z = end_pose.position.z();
    q.x = end_pose.rotation.x();
    q.y = end_pose.rotation.y();
    q.z = end_pose.rotation.z();
    q.w = end_pose.rotation.w();
    scan.pose.pose.orientation = q;

    // Undo the old rigid scan-end pose to recover body-frame points (with
    // LiDAR extrinsics already applied), then place each point at its own time.
    pcl::PointCloud<pcl::PointXYZINormal> cloud;
    pcl::fromROSMsg(scan.registered_cloud, cloud);
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      auto & point = cloud[i];
      const auto pose = interpolate_bootstrap_pose(
        *path, scan.raw_scan_start_sec + scan.raw_point_offsets_ms[i] * 1e-3);
      const Eigen::Vector3d raw_in_body = original_pose.rotation.conjugate() *
        (Eigen::Vector3d(point.x, point.y, point.z) - original_pose.position);
      const Eigen::Vector3d world = pose.rotation * raw_in_body + pose.position;
      point.x = static_cast<float>(world.x());
      point.y = static_cast<float>(world.y());
      point.z = static_cast<float>(world.z());
    }
    const auto header = scan.registered_cloud.header;
    pcl::toROSMsg(cloud, scan.registered_cloud);
    scan.registered_cloud.header = header;
  }
  std::cout << "Startup deskew: anchored to the first deskewed scan; "
            << "constant-twist edge estimate before first sample "
            << std::max(0.0, motion.front().stamp - path->front().stamp) * 1e3
            << " ms, after last sample "
            << std::max(0.0, path->back().stamp - motion.back().stamp) * 1e3
            << " ms\n";
  return pending.size();
}
#endif

bool same_serialized_record(
  const rosbag2_storage::SerializedBagMessage & expected,
  const rosbag2_storage::SerializedBagMessage & actual)
{
  if (expected.topic_name != actual.topic_name ||
    expected.time_stamp != actual.time_stamp ||
    !expected.serialized_data || !actual.serialized_data)
  {
    return false;
  }

  const auto & expected_data = *expected.serialized_data;
  const auto & actual_data = *actual.serialized_data;
  return expected_data.buffer_length == actual_data.buffer_length &&
         (expected_data.buffer_length == 0U ||
         std::memcmp(
           expected_data.buffer, actual_data.buffer, expected_data.buffer_length) == 0);
}

struct PassthroughVerification
{
  std::uint64_t original_records = 0;
  std::uint64_t generated_records = 0;
};

PassthroughVerification verify_passthrough(
  const std::string & input_uri, const std::string & output_uri,
  std::uint64_t expected_original_records)
{
  rosbag2_storage::StorageOptions input_storage;
  input_storage.uri = input_uri;
  input_storage.storage_id = "mcap";
  rosbag2_storage::StorageOptions output_storage;
  output_storage.uri = output_uri;
  output_storage.storage_id = "mcap";

  rosbag2_cpp::Reader input_reader;
  rosbag2_cpp::Reader output_reader;
  input_reader.open(input_storage, rosbag2_cpp::ConverterOptions{});
  output_reader.open(output_storage, rosbag2_cpp::ConverterOptions{});
  PassthroughVerification verification;
  while (input_reader.has_next()) {
    const auto expected = input_reader.read_next();
    bool matched = false;
    while (output_reader.has_next()) {
      const auto actual = output_reader.read_next();
      if (same_serialized_record(*expected, *actual)) {
        matched = true;
        ++verification.original_records;
        break;
      }
      ++verification.generated_records;
    }
    if (!matched) {
      throw std::runtime_error(
              "post-write preservation check failed before input record " +
              std::to_string(verification.original_records + 1U) +
              " on topic '" + expected->topic_name + "'");
    }
  }
  while (output_reader.has_next()) {
    (void)output_reader.read_next();
    ++verification.generated_records;
  }
  output_reader.close();
  input_reader.close();

  if (verification.original_records != expected_original_records) {
    throw std::runtime_error(
            "post-write preservation count mismatch: expected " +
            std::to_string(expected_original_records) + ", verified " +
            std::to_string(verification.original_records));
  }
  return verification;
}

}  // namespace

void print_usage(const char * executable)
{
  std::cout << "Usage: " << executable
            << " --input <bag.mcap|bag_directory> --output <new_bag_directory>"
            << " --config <fast_lio_params.yaml>\n";
}

Options parse_options(int argc, char ** argv)
{
  Options options;

  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument == "-h" || argument == "--help") {
      print_usage(argv[0]);
      std::exit(EXIT_SUCCESS);
    }

    std::string assigned_value;
    if (argument == "--input") {
      assign_once(
        options.input_uri, require_option_value(argc, argv, index, argument), argument);
    } else if (split_assignment(argument, "--input", assigned_value)) {
      assign_once(options.input_uri, std::move(assigned_value), "--input");
    } else if (argument == "--output") {
      assign_once(
        options.output_uri, require_option_value(argc, argv, index, argument), argument);
    } else if (split_assignment(argument, "--output", assigned_value)) {
      assign_once(options.output_uri, std::move(assigned_value), "--output");
    } else if (argument == "--config") {
      assign_once(
        options.config_path, require_option_value(argc, argv, index, argument), argument);
    } else if (split_assignment(argument, "--config", assigned_value)) {
      assign_once(options.config_path, std::move(assigned_value), "--config");
    } else {
      throw std::invalid_argument("unknown argument: " + argument);
    }
  }

  if (options.input_uri.empty()) {
    throw std::invalid_argument("--input is required");
  }
  if (options.output_uri.empty()) {
    throw std::invalid_argument("--output is required");
  }
  if (options.config_path.empty()) {
    throw std::invalid_argument("--config is required");
  }
  return options;
}

int transform_bag(const Options & options, SlamEngine & engine)
{
  validate_paths(options);

  rosbag2_cpp::Reader reader;
  rosbag2_cpp::Writer writer;
  bool reader_open = false;
  bool writer_open = false;

  std::uint64_t copied_records = 0;
  std::uint64_t lidar_records = 0;
  std::uint64_t imu_records = 0;
  std::uint64_t processed_scan_records = 0;
  std::uint64_t consumed_without_solution = 0;
  std::uint64_t bootstrap_records = 0;
#ifdef FASTLIO_HEADLESS
  std::size_t deskewed_bootstrap_records = 0;
#endif
  std::uint64_t optimized_solution_records = 0;
  std::uint64_t registered_cloud_records = 0;
  std::uint64_t bridge_records = 0;
  PassthroughVerification verification;
  std::unordered_map<std::string, std::uint64_t> copied_by_topic;
  std::deque<rcutils_time_point_value_t> pending_lidar_timestamps;

  try {
    rosbag2_storage::StorageOptions input_storage;
    input_storage.uri = options.input_uri;
    input_storage.storage_id = "mcap";
    reader.open(input_storage, rosbag2_cpp::ConverterOptions{});
    reader_open = true;

    const auto input_metadata = reader.get_metadata();
    auto input_topics = reader.get_all_topics_and_types();
    std::unordered_map<std::string, rosbag2_storage::TopicMetadata> topics_by_name;
    for (const auto & topic : input_topics) {
      const auto inserted = topics_by_name.emplace(topic.name, topic);
      if (!inserted.second && inserted.first->second.type != topic.type) {
        throw std::runtime_error("input bag contains conflicting metadata for " + topic.name);
      }
    }

    // Metadata retains channels even when they have no messages. Supplement the storage query so
    // those channels are also created in the output bag.
    for (const auto & information : input_metadata.topics_with_message_count) {
      if (topics_by_name.emplace(
          information.topic_metadata.name, information.topic_metadata).second)
      {
        input_topics.push_back(information.topic_metadata);
      }
    }

    if (topics_by_name.count(kPathTopic) != 0U) {
      throw std::runtime_error(
              "input already contains /path; refusing to mix an existing trajectory with FAST-LIO");
    }
    if (topics_by_name.count(kRegisteredCloudTopic) != 0U) {
      throw std::runtime_error(
              "input already contains /cloud_registered; refusing to mix registered scans");
    }

    const std::string lidar_type = engine.uses_livox_custom_message() ?
      rosidl_generator_traits::name<livox_ros_driver2::msg::CustomMsg>() :
      rosidl_generator_traits::name<sensor_msgs::msg::PointCloud2>();
    const std::string imu_type = rosidl_generator_traits::name<sensor_msgs::msg::Imu>();
    require_topic_type(topics_by_name, engine.lidar_topic(), lidar_type);
    require_topic_type(topics_by_name, engine.imu_topic(), imu_type);
    require_generated_tf_compatibility(topics_by_name, kTfTopic);
    require_generated_tf_compatibility(topics_by_name, kTfStaticTopic);
#ifdef FASTLIO_HEADLESS
    const auto twist_topic = topics_by_name.find(kVehicleTwistTopic);
    const bool has_vehicle_twist = twist_topic != topics_by_name.end() &&
      twist_topic->second.type ==
      rosidl_generator_traits::name<geometry_msgs::msg::TwistStamped>();
#endif

    std::unordered_map<std::string, std::uint64_t> expected_by_topic;
    for (const auto & information : input_metadata.topics_with_message_count) {
      expected_by_topic[information.topic_metadata.name] += information.message_count;
    }
    for (const auto & topic : input_topics) {
      expected_by_topic.try_emplace(topic.name, 0U);
    }
    if (expected_by_topic[engine.lidar_topic()] == 0U) {
      throw std::runtime_error("selected lidar topic contains no messages: " + engine.lidar_topic());
    }
    if (expected_by_topic[engine.imu_topic()] == 0U) {
      throw std::runtime_error("selected IMU topic contains no messages: " + engine.imu_topic());
    }

    const std::string tf_type = rosidl_generator_traits::name<tf2_msgs::msg::TFMessage>();
    const std::string path_type = rosidl_generator_traits::name<nav_msgs::msg::Path>();
    const std::string cloud_type =
      rosidl_generator_traits::name<sensor_msgs::msg::PointCloud2>();

    rosbag2_storage::StorageOptions output_storage;
    output_storage.uri = options.output_uri;
    output_storage.storage_id = "mcap";
    output_storage.max_cache_size = 0;
    writer.open(output_storage, rosbag2_cpp::ConverterOptions{});
    writer_open = true;

    for (const auto & topic : input_topics) {
      writer.create_topic(topic);
    }

    if (topics_by_name.count(kTfTopic) == 0U) {
      rclcpp::QoS qos(rclcpp::KeepLast(100));
      qos.reliable().durability_volatile();
      writer.create_topic(make_topic(kTfTopic, tf_type, qos));
    }
    if (topics_by_name.count(kTfStaticTopic) == 0U) {
      rclcpp::QoS qos(rclcpp::KeepLast(1));
      qos.reliable().transient_local();
      writer.create_topic(make_topic(kTfStaticTopic, tf_type, qos));
    }
    {
      rclcpp::QoS qos(rclcpp::KeepLast(1));
      qos.reliable().durability_volatile();
      writer.create_topic(make_topic(kPathTopic, path_type, qos));
    }
    {
      rclcpp::QoS qos(rclcpp::KeepLast(1));
      qos.best_effort().durability_volatile();
      writer.create_topic(make_topic(kRegisteredCloudTopic, cloud_type, qos));
    }

    tf2::BufferCore static_tf_buffer;
    bool bridge_written = false;
    nav_msgs::msg::Path cumulative_path;
    rcutils_time_point_value_t final_solution_timestamp = 0;
    auto write_result = [&](SlamResult & solution, rcutils_time_point_value_t record_time) {
        cumulative_path.header = solution.pose.header;
        cumulative_path.poses.push_back(solution.pose);
        tf2_msgs::msg::TFMessage tf_message;
        tf_message.transforms.push_back(std::move(solution.map_to_body));
        write_generated(writer, tf_message, kTfTopic, record_time);
        write_generated(writer, solution.registered_cloud, kRegisteredCloudTopic, record_time);
        ++registered_cloud_records;
        final_solution_timestamp = record_time;
      };
#ifdef FASTLIO_HEADLESS
    constexpr std::size_t max_pending_bootstrap = 8;
    constexpr std::size_t max_startup_motion_samples = 256;
    bool awaiting_startup_anchor = true;
    std::vector<geometry_msgs::msg::TwistStamped> startup_twists;
    std::vector<QueuedBootstrap> pending_bootstrap;
    auto flush_startup = [&](const SlamResult * anchor) {
        std::vector<BodyMotion> startup_motion;
        if (anchor && !pending_bootstrap.empty()) {
          // Earlier twists can precede the first recorded /tf_static. Resolve
          // them now, for output only. Never feed delayed twists to the EKF.
          for (const auto & twist : startup_twists) {
            try {
              if (auto motion = motion_at_imu(static_tf_buffer, engine.imu_frame(), twist)) {
                startup_motion.push_back(*motion);
              }
            } catch (const tf2::TransformException &) {
              // Still no static sensor chain for this measurement.
            }
          }
          std::stable_sort(
            startup_motion.begin(), startup_motion.end(),
            [](const BodyMotion & a, const BodyMotion & b) {return a.stamp < b.stamp;});
          startup_motion.erase(
            std::unique(
              startup_motion.begin(), startup_motion.end(),
              [](const BodyMotion & a, const BodyMotion & b) {return a.stamp == b.stamp;}),
            startup_motion.end());
        }
        deskewed_bootstrap_records = deskew_startup(pending_bootstrap, startup_motion, anchor);
        for (auto & item : pending_bootstrap) {
          write_result(item.result, item.record_time);
        }
        pending_bootstrap.clear();
        startup_twists.clear();
        awaiting_startup_anchor = false;
      };
#endif

    std::cout << "Reading " << input_metadata.message_count
              << " input records in ROS 2 storage order..." << std::endl;

    while (reader.has_next()) {
      auto source = reader.read_next();
      if (!source) {
        throw std::runtime_error("MCAP reader returned a null record");
      }
      if (topics_by_name.count(source->topic_name) == 0U) {
        throw std::runtime_error(
                "record refers to a topic without metadata: " + source->topic_name);
      }

      // This exact reader-owned object is written first. Its serialized payload, topic name, and
      // Humble rosbag timestamp are not modified.
      writer.write(source);
      ++copied_records;
      ++copied_by_topic[source->topic_name];

      if (source->topic_name == kTfStaticTopic) {
        auto tf_message = deserialize_copy<tf2_msgs::msg::TFMessage>(*source);
        for (const auto & transform : tf_message->transforms) {
          if (!static_tf_buffer.setTransform(transform, "fastlio_headless_input", true)) {
            std::cerr << "Warning: ignored invalid static transform "
                      << transform.header.frame_id << " -> " << transform.child_frame_id
                      << " at bag timestamp " << source->time_stamp << std::endl;
          }
        }

        if (engine.sensor_tree_bridge_enabled() && !bridge_written) {
          try {
            auto bridge = static_tf_buffer.lookupTransform(
              engine.imu_frame(), engine.base_frame(), tf2::TimePointZero);
            bridge.header.frame_id = "body";
            bridge.child_frame_id = engine.base_frame();
            if (stamp_is_zero(bridge.header.stamp)) {
              bridge.header.stamp = static_cast<builtin_interfaces::msg::Time>(
                rclcpp::Time(source->time_stamp, RCL_ROS_TIME));
            }

            tf2_msgs::msg::TFMessage generated_bridge;
            generated_bridge.transforms.push_back(std::move(bridge));
            write_generated(
              writer, generated_bridge, kTfStaticTopic, source->time_stamp);
            bridge_written = true;
            ++bridge_records;
          } catch (const tf2::TransformException &) {
            // A later /tf_static record may complete the chain.
          }
        }
      }

      bool sensor_record = false;
      if (source->topic_name == engine.lidar_topic()) {
        sensor_record = true;
        if (engine.uses_livox_custom_message()) {
          engine.feed_lidar(deserialize_copy<livox_ros_driver2::msg::CustomMsg>(*source));
        } else {
          engine.feed_lidar(deserialize_copy<sensor_msgs::msg::PointCloud2>(*source));
        }
        pending_lidar_timestamps.push_back(source->time_stamp);
        ++lidar_records;
      } else if (source->topic_name == engine.imu_topic()) {
        sensor_record = true;
        engine.feed_imu(deserialize_copy<sensor_msgs::msg::Imu>(*source));
        ++imu_records;
      }
#ifdef FASTLIO_HEADLESS
      else if (has_vehicle_twist && source->topic_name == kVehicleTwistTopic) {
        // The original serialized record has already been written unchanged.
        // Only an optional initialization prior is transformed into the IMU
        // frame and shifted from the twist origin to the IMU origin.
        try {
          auto message = deserialize_copy<geometry_msgs::msg::TwistStamped>(*source);
          const auto &header = message->header;
          const auto &linear = message->twist.linear;
          const auto &angular = message->twist.angular;
          if (header.frame_id.empty() || engine.imu_frame().empty() ||
              header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000U ||
              stamp_is_zero(header.stamp) ||
              !std::isfinite(linear.x) || !std::isfinite(linear.y) ||
              !std::isfinite(linear.z) || !std::isfinite(angular.x) ||
              !std::isfinite(angular.y) || !std::isfinite(angular.z))
          {
            continue;
          }
          if (awaiting_startup_anchor && startup_twists.size() < max_startup_motion_samples) {
            startup_twists.push_back(*message);
          }
          const auto motion = motion_at_imu(static_tf_buffer, engine.imu_frame(), *message);
          if (!motion) {
            continue;
          }
          auto prior = std::make_unique<geometry_msgs::msg::Vector3Stamped>();
          prior->header = header;
          prior->header.frame_id = engine.imu_frame();
          prior->vector.x = motion->velocity.x();
          prior->vector.y = motion->velocity.y();
          prior->vector.z = motion->velocity.z();
          engine.feed_body_velocity(std::move(prior));
          sensor_record = true;
        } catch (const std::exception &) {
          // Invalid or unresolved optional records never alter the bag or
          // interrupt processing. Initialization reports absent valid priors.
        }
      }
#endif

      if (!sensor_record) {
        continue;
      }

      while (true) {
        SlamResult solution;
        const auto status = engine.process_next(solution);
        if (status == ProcessStatus::waiting) {
          break;
        }
        if (pending_lidar_timestamps.empty()) {
          throw std::runtime_error(
                  "FAST-LIO consumed a scan without a matching input LiDAR record");
        }
        const auto lidar_record_timestamp = pending_lidar_timestamps.front();
        pending_lidar_timestamps.pop_front();
        ++processed_scan_records;
        if (status == ProcessStatus::consumed) {
          ++consumed_without_solution;
          continue;
        }

        if (status == ProcessStatus::bootstrap) {
          ++bootstrap_records;
        } else {
          ++optimized_solution_records;
        }
#ifdef FASTLIO_HEADLESS
        if (awaiting_startup_anchor) {
          if (!solution.raw_point_offsets_ms.empty()) {
            if (pending_bootstrap.size() < max_pending_bootstrap) {
              pending_bootstrap.push_back({std::move(solution), lidar_record_timestamp});
              continue;
            }
            flush_startup(nullptr);
          } else {
            flush_startup(&solution);
          }
        }
#endif
        write_result(solution, lidar_record_timestamp);
      }
    }
#ifdef FASTLIO_HEADLESS
    if (awaiting_startup_anchor) {
      flush_startup(nullptr);
    }
#endif

    if (copied_records != input_metadata.message_count) {
      throw std::runtime_error(
              "input-copy validation failed: metadata reports " +
              std::to_string(input_metadata.message_count) + " records, copied " +
              std::to_string(copied_records));
    }
    for (const auto & expected : expected_by_topic) {
      if (copied_by_topic[expected.first] != expected.second) {
        throw std::runtime_error(
                "input-copy validation failed for '" + expected.first + "': expected " +
                std::to_string(expected.second) + ", copied " +
                std::to_string(copied_by_topic[expected.first]));
      }
    }
    if (lidar_records == 0U || imu_records == 0U) {
      throw std::runtime_error("no selected lidar or IMU records were fed to FAST-LIO");
    }
    const auto result_records = bootstrap_records + optimized_solution_records;
    if (optimized_solution_records == 0U) {
      throw std::runtime_error("FAST-LIO produced no SLAM solution");
    }
    if (!pending_lidar_timestamps.empty() || processed_scan_records != lidar_records) {
      throw std::runtime_error(
              "headless FAST-LIO did not process every input LiDAR scan: fed " +
              std::to_string(lidar_records) + ", processed " +
              std::to_string(processed_scan_records) + ", pending " +
              std::to_string(pending_lidar_timestamps.size()));
    }
    if (consumed_without_solution != 0U || result_records != lidar_records ||
      registered_cloud_records != lidar_records)
    {
      throw std::runtime_error(
              "headless FAST-LIO did not produce one result per input LiDAR scan: LiDAR " +
              std::to_string(lidar_records) + ", results " +
              std::to_string(result_records) + ", registered clouds " +
              std::to_string(registered_cloud_records) + ", unsolved " +
              std::to_string(consumed_without_solution));
    }
    if (engine.sensor_tree_bridge_enabled() && !bridge_written) {
      throw std::runtime_error(
              "could not build the configured static transform chain from '" +
              engine.imu_frame() + "' to '" + engine.base_frame() + "'");
    }

    // The result bag contains one cumulative trajectory. Its ROS header stamp remains the last
    // solved LiDAR scan time; its Humble rosbag timestamp is copied from that LiDAR's input record.
    // Registered clouds are written beside each result so playback preserves scan cadence.
    write_generated(
      writer, cumulative_path, kPathTopic, final_solution_timestamp);

    writer.close();
    writer_open = false;
    reader.close();
    reader_open = false;
    verification = verify_passthrough(
      options.input_uri, options.output_uri, input_metadata.message_count);
  } catch (...) {
    if (writer_open) {
      try {
        writer.close();
      } catch (...) {
      }
    }
    if (reader_open) {
      try {
        reader.close();
      } catch (...) {
      }
    }
    throw;
  }

  std::cout << "Headless FAST-LIO bag transform complete\n"
            << "  copied input records: " << copied_records
            << " (serialized payloads and Humble rosbag timestamps unchanged)\n"
            << "  verified input records: " << verification.original_records
            << " (exact topic, payload, timestamp, and storage order)\n"
            << "  lidar records fed:   " << lidar_records << "\n"
            << "  IMU records fed:     " << imu_records << "\n"
            << "  LiDAR scans processed:" << processed_scan_records << "\n"
            << "  bootstrap estimates: " << bootstrap_records << "\n"
#ifdef FASTLIO_HEADLESS
            << "  startup scans deskewed using vehicle twist: " << deskewed_bootstrap_records << "\n"
#endif
            << "  optimized solutions: " << optimized_solution_records << "\n"
            << "  all result frames:   "
            << (bootstrap_records + optimized_solution_records) << "\n"
            << "  generated /tf:       "
            << (bootstrap_records + optimized_solution_records) << "\n"
            << "  generated /path:     1 (cumulative)\n"
            << "  registered scans:    " << registered_cloud_records << "\n"
            << "  generated /tf_static:" << bridge_records << "\n"
            << "  all generated records: " << verification.generated_records << "\n"
            << "  output: " << options.output_uri << std::endl;
  return 0;
}

}  // namespace fast_lio::headless
