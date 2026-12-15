/**
 * @file MultiSenseSecondaryApplication.hh
 *
 * Public types and protocol helpers for MultiSense secondary applications.
 *
 * Copyright 2026
 * Carnegie Robotics, LLC
 * 4501 Hatfield Street, Pittsburgh, PA 15201
 * http://www.carnegierobotics.com
 *
 * All rights reserved.
 **/

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <MultiSense/utility/BufferStream.hh>

#include "MultiSenseChannel.hh"

namespace multisense
{
namespace secondary_application
{
namespace thermal
{

///
/// @brief The name used to identify the thermal secondary application
///
inline constexpr char APPLICATION_NAME[] = "crl_thermal";

///
/// @brief The status reported by a thermal imager slot
///
enum class ImagerState : uint8_t
{
    NO_LINK = 0,
    LINK_PRESENT = 1,
    OPERATIONAL = 2,
};

///
/// @brief The number of thermal imager slots supported by a hardware revision
/// @return The slot count, or zero for an unsupported revision
///
MULTISENSE_API std::size_t imager_count(MultiSenseInfo::DeviceInfo::HardwareRevision hardware_revision);

///
/// @brief Decode the state of an imager from the device's thermal configuration or frame group
///
/// STT6 reports presence only. A present STT6 imager is reported as OPERATIONAL.
///
/// @param hardware_revision The hardware revision of the connected device
/// @param imager_enable_mask The raw mask from Config or FrameGroup
/// @param imager_id The same numeric imager ID used for images and calibration
/// @return The imager state, or std::nullopt for unsupported hardware, an invalid ID,
///         or an unrecognized state
///
MULTISENSE_API std::optional<ImagerState> imager_state(
    MultiSenseInfo::DeviceInfo::HardwareRevision hardware_revision,
    uint32_t imager_enable_mask,
    std::size_t imager_id);

///
/// @brief Imager correction-mask bits
///
/// The mask is global: one value is applied to every enabled imager
enum class PostProcessing : uint16_t
{
    FFC = (1u << 0),
    GAIN = (1u << 1),
    TEMPERATURE = (1u << 2),
    BAD_PIXEL = (1u << 3),
    COLUMN_NOISE = (1u << 4),
    ROW_NOISE = (1u << 5),
    TEMPORAL_FILTER = (1u << 6),
    SPATIAL_NOISE = (1u << 7),
    SUPPLEMENTAL_FFC = (1u << 8),
    HIGH_PASS = (1u << 9),
    BAD_PIXEL_COLUMN = (1u << 10),
};

///
/// @brief The bitwise-or of every defined PostProcessing value
///
/// A mask with any other bit set is rejected.
///
inline constexpr uint16_t POST_PROCESSING_VALID = 0x07FFu;

///
/// @brief The current thermal secondary-application configuration
///
struct Config
{
    ///
    /// @brief True when the application produces rectified images; writable
    ///
    bool rectified = false;

    ///
    /// @brief The number of bits used to represent each pixel; writable as 8 or 16
    ///
    /// Normalized 8bpp or raw 16bpp. Switching it restarts the pipeline, which also clears post_proc_mask.
    ///
    uint8_t bits_per_pixel = 0;

    ///
    /// @brief The imager correction mask, a bitwise-or of PostProcessing values;
    ///        writable
    ///
    std::optional<uint16_t> post_proc_mask = std::nullopt;

    ///
    /// @brief The maximum number of imagers supported by the application; read-only
    ///
    uint8_t max_imagers = 0;

    ///
    /// @brief Raw imager status mask for imager_state(). This field is read-only.
    ///
    uint32_t imager_enable_mask = 0;

    ///
    /// @brief The image width in pixels; read-only
    ///
    uint16_t width = 0;

    ///
    /// @brief The image height in pixels; read-only
    ///
    uint16_t height = 0;
};

///
/// @brief Query the active thermal application's configuration
///
/// @param channel The channel connected to the device
/// @return The current configuration, or std::nullopt when it could not be retrieved
///
MULTISENSE_API std::optional<Config> query_config(Channel &channel);

///
/// @brief Send the writable settings from a thermal configuration
///
/// @param channel The channel connected to the device
/// @param config The desired configuration
/// @return The status of the first failed control request, or Status::OK
/// @throws std::invalid_argument if bits_per_pixel is not 8 or 16, or if
///         post_proc_mask has bits outside the defined PostProcessing set
///
/// @note Changing bits_per_pixel restarts the imaging pipeline, which clears the correction mask
///
MULTISENSE_API Status send_config(Channel &channel, const Config &config);

///
/// @brief Parse one imager's calibration from the YAML representation used by the thermal application
///
/// Both the compact representation returned by the thermal application and OpenCV FileStorage
/// matrices are accepted.
///
/// @param data The calibration YAML
/// @return The standard MultiSense calibration, or std::nullopt when the YAML is invalid
///
MULTISENSE_API std::optional<CameraCalibration> deserialize_calibration(const std::string &data);

///
/// @brief Serialize a standard MultiSense calibration for the thermal application
///
/// @param calibration The single-imager calibration to serialize
/// @return The calibration YAML accepted by the thermal application
/// @throws std::invalid_argument if the distortion type and coefficient count do not agree
///
MULTISENSE_API std::string serialize_calibration(const CameraCalibration &calibration);

///
/// @brief Query one imager's calibration
///
/// Works without any stream running, but the thermal application must be active
///
/// @param channel The channel connected to the device
/// @param imager_id The imager to read, in canonical order
/// @return The calibration, or std::nullopt when it could not be retrieved
///
MULTISENSE_API std::optional<CameraCalibration> get_calibration(Channel &channel,
                                                               uint8_t imager_id);

///
/// @brief Upload one imager's calibration
///
/// The device validates and stages the calibration. After the upload completes,
/// this function stops and restarts the thermal stream so the calibration is
/// written to the imager's flash and loaded before the function returns.
/// Invalid calibrations are rejected without being stored.
///
/// @param channel The channel connected to the device
/// @param imager_id The imager to write, in canonical order
/// @param calibration The standard MultiSense calibration to upload
/// @return The status of the upload or thermal-stream restart
/// @throws std::invalid_argument if the calibration cannot be represented for the device
///
MULTISENSE_API Status set_calibration(Channel &channel, uint8_t imager_id,
                                     const CameraCalibration &calibration);

///
/// @brief Thermal-specific metadata paired with the standard MultiSense image type
///
struct ThermalImage
{
    ///
    /// @brief The application-defined imager identifier
    ///
    uint8_t imager_id = 0;

    ///
    /// @brief True when the image has been rectified
    ///
    bool rectified = false;

    ///
    /// @brief The thermal image and its standard image metadata
    ///
    multisense::Image image{};
};

///
/// @brief A synchronized set of images produced by the thermal secondary application
///
struct FrameGroup
{
    ///
    /// @brief The frame identifier shared by the images in this group
    ///
    int64_t frame_id = 0;

    ///
    /// @brief The camera timestamp associated with this frame group
    ///
    TimeT camera_timestamp{};

    ///
    /// @brief True when the camera timestamp is synchronized to a PTP master
    ///
    bool ptp_locked = false;

    ///
    /// @brief Raw, device-specific imager status mask, decoded by imager_state()
    ///
    uint32_t imager_enable_mask = 0;

    ///
    /// @brief The images contained in this frame group
    ///
    std::vector<ThermalImage> images{};
};

///
/// @brief Validate and convert a thermal payload into public, zero-copy image views
///
/// @param payload The thermal frame-group payload
/// @return The decoded frame group, or std::nullopt when the payload is too small
///
MULTISENSE_API std::optional<FrameGroup> deserialize_frame_group(
    const BufferWrapper &payload);

///
/// @brief Validate and convert a shared thermal payload into public, zero-copy image views
///
/// @param payload The shared thermal frame-group payload
/// @return The decoded frame group, or std::nullopt when the payload is null or too small
///
MULTISENSE_API std::optional<FrameGroup> deserialize_frame_group(
    const std::shared_ptr<const BufferWrapper> &payload);

} // namespace thermal
} // namespace secondary_application

// Generic payload codecs

///
/// @brief Deserialize an opaque secondary-application payload as a MultiSenseWire type
///
/// WireType must provide a static WIRE_SIZE member and a constructor accepting
/// BufferStreamReader&.
///
/// @tparam WireType The MultiSenseWire type represented by the payload
/// @param payload A pointer to the first payload byte
/// @param payload_size The number of bytes in the payload
/// @return The deserialized object, or std::nullopt when the payload is too small
///
template<typename WireType>
std::optional<WireType> deserialize_secondary_application_payload(
    const uint8_t *payload, std::size_t payload_size)
{
    if (payload == nullptr || payload_size < WireType::WIRE_SIZE)
    {
        return std::nullopt;
    }

    crl::multisense::details::utility::BufferStreamReader reader(payload, payload_size);
    return WireType(reader);
}

///
/// @brief Deserialize an opaque secondary-application payload stored in a byte vector
///
/// @tparam WireType The MultiSenseWire type represented by the payload
/// @param payload The payload bytes
/// @return The deserialized object, or std::nullopt when the payload is too small
///
template<typename WireType>
std::optional<WireType> deserialize_secondary_application_payload(
    const std::vector<uint8_t> &payload)
{
    return deserialize_secondary_application_payload<WireType>(payload.data(), payload.size());
}

///
/// @brief Deserialize an opaque secondary-application payload view
///
/// @tparam WireType The MultiSenseWire type represented by the payload
/// @param payload The payload view
/// @return The deserialized object, or std::nullopt when the payload is too small
///
template<typename WireType>
std::optional<WireType> deserialize_secondary_application_payload(
    const BufferWrapper &payload)
{
    return deserialize_secondary_application_payload<WireType>(payload.data(), payload.size());
}

///
/// @brief Serialize a MultiSenseWire type as an opaque secondary-application payload
///
/// WireType must provide a static WIRE_SIZE member and serialize(BufferStreamWriter&).
///
/// @tparam WireType The MultiSenseWire type to serialize
/// @param message The message to serialize
/// @return The serialized payload bytes
///
template<typename WireType>
std::vector<uint8_t> serialize_secondary_application_payload(WireType message)
{
    crl::multisense::details::utility::BufferStreamWriter writer(WireType::WIRE_SIZE);
    message.serialize(writer);
    const auto *data = static_cast<const uint8_t *>(writer.data());
    return std::vector<uint8_t>(data, data + writer.tell());
}

// Built-in thermal payload codecs

///
/// @brief Deserialize a thermal secondary-application configuration payload
///
/// @param payload A pointer to the first payload byte
/// @param payload_size The number of bytes in the payload
/// @return The decoded configuration, or std::nullopt when the payload is invalid
///
template<>
MULTISENSE_API std::optional<secondary_application::thermal::Config>
deserialize_secondary_application_payload<secondary_application::thermal::Config>(
    const uint8_t *payload, std::size_t payload_size);

///
/// @brief Serialize a thermal secondary-application configuration
///
/// @param config The configuration to serialize
/// @return The serialized configuration payload
///
template<>
MULTISENSE_API std::vector<uint8_t> serialize_secondary_application_payload(
    secondary_application::thermal::Config config);

// Typed channel helpers

///
/// @brief Retrieve and deserialize the active secondary application's configuration
///
/// ConfigType may be a MultiSenseWire message or a public application type with an
/// explicit specialization supplied by LibMultiSense.
///
/// @tparam ConfigType The configuration type to retrieve
/// @param channel The channel connected to the device
/// @return The decoded configuration, or std::nullopt when it could not be retrieved
///
template<typename ConfigType>
std::optional<ConfigType> get_secondary_application_config(Channel &channel)
{
    const auto payload = channel.get_secondary_application_config();
    if (!payload)
    {
        return std::nullopt;
    }
    return deserialize_secondary_application_payload<ConfigType>(*payload);
}

///
/// @brief Serialize and send a typed control request to the active secondary application
///
/// ControlType may be a MultiSenseWire message or a public application type with an
/// explicit specialization supplied by LibMultiSense.
///
/// @tparam ControlType The control type to send
/// @param channel The channel connected to the device
/// @param control The control request to serialize and send
/// @return The status of the control request
///
template<typename ControlType>
Status send_secondary_application_control(Channel &channel, ControlType control)
{
    return channel.send_secondary_application_control(
        serialize_secondary_application_payload(std::move(control)));
}

} // namespace multisense
