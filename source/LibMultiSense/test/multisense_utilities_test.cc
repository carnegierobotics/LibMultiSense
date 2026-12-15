/**
 * @file multisense_utilities_test.cc
 *
 * Copyright 2013-2025
 * Carnegie Robotics, LLC
 * 4501 Hatfield Street, Pittsburgh, PA 15201
 * http://www.carnegierobotics.com
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Carnegie Robotics, LLC nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL CARNEGIE ROBOTICS, LLC BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Significant history (date, user, job code, action):
 *   2025-01-10, malvarado@carnegierobotics.com, IRAD, Created file.
 **/

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <memory>

#include <gtest/gtest.h>

#include <MultiSense/MultiSenseUtilities.hh>
#include <MultiSense/MultiSenseSecondaryApplication.hh>
#include <MultiSense/wire/ThermalMessage.hh>

using namespace multisense;

namespace
{

class SecondaryApplicationTestChannel final : public Channel
{
public:
    std::optional<std::vector<uint8_t>> config_payload;
    std::vector<std::vector<uint8_t>> control_payloads;
    std::vector<std::vector<DataSource>> start_requests;
    std::vector<std::vector<DataSource>> stop_requests;
    Status control_status = Status::OK;
    Status start_status = Status::OK;
    Status stop_status = Status::OK;

    Status start_streams(const std::vector<DataSource> &sources) override
    {
        start_requests.push_back(sources);
        return start_status;
    }
    Status stop_streams(const std::vector<DataSource> &sources) override
    {
        stop_requests.push_back(sources);
        return stop_status;
    }
    void add_image_frame_callback(std::function<void(const ImageFrame &)>) override {}
    void add_imu_frame_callback(std::function<void(const ImuFrame &)>) override {}
    std::optional<std::vector<uint8_t>> get_secondary_application_config() override
    {
        return config_payload;
    }
    Status send_secondary_application_control(const std::vector<uint8_t> &control) override
    {
        control_payloads.push_back(control);
        return control_status;
    }
    void add_secondary_application_callback(
        std::function<void(const SecondaryApplicationData &)>) override {}
    Status connect(const Channel::Config &) override {return Status::OK;}
    void disconnect() override {}
    std::optional<ImageFrame> get_next_image_frame() override {return std::nullopt;}
    std::optional<ImuFrame> get_next_imu_frame() override {return std::nullopt;}
    std::optional<SecondaryApplicationData>
    get_next_secondary_application_data() override {return std::nullopt;}
    MultiSenseConfig get_config() override {return {};}
    Status set_config(const MultiSenseConfig &) override {return Status::OK;}
    Status send_request(const MultiSenseRequest &) override {return Status::UNSUPPORTED;}
    StereoCalibration get_calibration() override {return {};}
    Status set_calibration(const StereoCalibration &) override {return Status::OK;}
    MultiSenseInfo get_info() override {return {};}
    Status set_device_info(const MultiSenseInfo::DeviceInfo &, const std::string &) override
    {
        return Status::OK;
    }
    std::optional<MultiSenseStatus> get_system_status() override {return std::nullopt;}
    Status set_network_config(const MultiSenseInfo::NetworkInfo &,
                              const std::optional<std::string> &) override
    {
        return Status::OK;
    }
};

const std::string thermal_calibration_yaml = R"yaml(M:
  rows: 3
  cols: 3
  data: [530.4502721474282, 0.0, 322.0, 0.0, 530.7201013027634, 258.0, 0.0, 0.0, 1.0]
D:
  rows: 1
  cols: 8
  data: [-0.3248406083797826, 0.03503164536143042, 0.00014280067397728712, 1.839263727731578e-05, 0.07023470801529305, 0.0, 0.0, 0.0]
R:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
P:
  rows: 3
  cols: 4
  data: [530.4502721474282, 0.0, 322.0, 0.0, 0.0, 530.7201013027634, 258.0, 0.0, 0.0, 0.0, 1.0, 0.0]
)yaml";

std::vector<uint8_t> make_thermal_calibration_response(const uint8_t imager_id,
                                                       const bool staged,
                                                       const std::string &yaml)
{
    namespace wire = crl::multisense::details::wire;

    wire::ThermalCalibrationResponse response;
    response.magic = wire::THERMAL_CALIBRATION_MAGIC;
    response.version = wire::THERMAL_GROUP_VERSION;
    response.status = wire::THERMAL_CALIBRATION_OK;
    response.imagerId = imager_id;
    response.chunk = 0;
    response.chunkCount = 1;
    response.source = staged ? wire::THERMAL_CALIBRATION_SRC_STAGED
                             : wire::THERMAL_CALIBRATION_SRC_ACTIVE;
    response.totalLength = static_cast<uint32_t>(yaml.size());
    response.chunkLength = static_cast<uint32_t>(yaml.size());

    auto output = serialize_secondary_application_payload(response);
    output.insert(output.end(), yaml.begin(), yaml.end());
    return output;
}

} // namespace

TEST(thermal_imager_state, stt6_uses_two_presence_bits_per_deserializer)
{
    namespace thermal = secondary_application::thermal;
    using State = thermal::ImagerState;
    constexpr auto hardware = MultiSenseInfo::DeviceInfo::HardwareRevision::STT6;

    ASSERT_EQ(thermal::imager_count(hardware), 6u);
    for (std::size_t id = 0; id < thermal::imager_count(hardware); ++id)
    {
        SCOPED_TRACE(id);
        EXPECT_EQ(thermal::imager_state(hardware, 0x000u, id), State::NO_LINK);
        EXPECT_EQ(thermal::imager_state(hardware, 0x333u, id), State::OPERATIONAL);
        EXPECT_EQ(thermal::imager_state(hardware, 0x001u, id), id == 0 ? State::OPERATIONAL : State::NO_LINK);
        EXPECT_EQ(thermal::imager_state(hardware, 0x002u, id), id == 1 ? State::OPERATIONAL : State::NO_LINK);
        EXPECT_EQ(thermal::imager_state(hardware, 0x010u, id), id == 2 ? State::OPERATIONAL : State::NO_LINK);
    }

    EXPECT_EQ(thermal::imager_state(hardware, 0x200u, 5), State::OPERATIONAL);
    EXPECT_EQ(thermal::imager_state(hardware, 0xffffffffu, 6), std::nullopt);
}

TEST(thermal_imager_state, stt8_uses_one_four_bit_state_per_slot)
{
    namespace thermal = secondary_application::thermal;
    using State = thermal::ImagerState;
    constexpr auto hardware = MultiSenseInfo::DeviceInfo::HardwareRevision::STT8;

    ASSERT_EQ(thermal::imager_count(hardware), 8u);
    for (std::size_t id = 0; id < thermal::imager_count(hardware); ++id)
    {
        SCOPED_TRACE(id);
        EXPECT_EQ(thermal::imager_state(hardware, 0x00000000u, id), State::NO_LINK);
        EXPECT_EQ(thermal::imager_state(hardware, 0x11111111u, id), State::LINK_PRESENT);
        EXPECT_EQ(thermal::imager_state(hardware, 0x22222222u, id), State::OPERATIONAL);
        EXPECT_EQ(thermal::imager_state(hardware, 0xaaaaaaaau, id), std::nullopt);
        EXPECT_EQ(thermal::imager_state(hardware, 0x00220000u, id),
                  id == 4 || id == 5 ? State::OPERATIONAL : State::NO_LINK);
    }

    EXPECT_EQ(thermal::imager_state(hardware, 0x10221001u, 7), State::LINK_PRESENT);
    EXPECT_EQ(thermal::imager_state(hardware, 0x20000000u, 7), State::OPERATIONAL);
    EXPECT_EQ(thermal::imager_state(hardware, 0xffffffffu, 8), std::nullopt);
}

TEST(thermal_imager_state, other_revisions_have_no_thermal_slots)
{
    namespace thermal = secondary_application::thermal;
    constexpr auto hardware = MultiSenseInfo::DeviceInfo::HardwareRevision::S27;

    EXPECT_EQ(thermal::imager_count(hardware), 0u);
    EXPECT_EQ(thermal::imager_state(hardware, 0x22222222u, 0), std::nullopt);
}

TEST(secondary_application_payload, thermal_public_types)
{
    namespace thermal = multisense::secondary_application::thermal;
    namespace wire = crl::multisense::details::wire;

    thermal::Config input;
    input.rectified = true;
    input.bits_per_pixel = 16;
    input.max_imagers = 6;
    input.imager_enable_mask = 0x3f;
    input.width = 640;
    input.height = 512;

    const auto payload = serialize_secondary_application_payload(input);
    ASSERT_FALSE(payload.empty());

    const auto output =
        deserialize_secondary_application_payload<thermal::Config>(payload);
    ASSERT_TRUE(output);
    EXPECT_EQ(output->rectified, input.rectified);
    EXPECT_EQ(output->bits_per_pixel, input.bits_per_pixel);
    EXPECT_EQ(output->max_imagers, input.max_imagers);
    EXPECT_EQ(output->imager_enable_mask, input.imager_enable_mask);
    EXPECT_EQ(output->width, input.width);
    EXPECT_EQ(output->height, input.height);

    const auto round_trip_payload = serialize_secondary_application_payload(*output);
    const auto round_trip =
        deserialize_secondary_application_payload<wire::ThermalConfig>(round_trip_payload);
    ASSERT_TRUE(round_trip);
    EXPECT_EQ(round_trip->rectified, 1u);
    EXPECT_EQ(round_trip->bitsPerPixel, input.bits_per_pixel);
    EXPECT_EQ(round_trip->maxImagers, input.max_imagers);
    EXPECT_EQ(round_trip->imagerEnableMask, input.imager_enable_mask);
    EXPECT_EQ(round_trip->width, input.width);
    EXPECT_EQ(round_trip->height, input.height);

    EXPECT_FALSE(deserialize_secondary_application_payload<thermal::Config>(
        std::vector<uint8_t>{}));
}

TEST(secondary_application_payload, thermal_config_query_update_send)
{
    namespace thermal = multisense::secondary_application::thermal;
    namespace wire = crl::multisense::details::wire;

    wire::ThermalConfig wire_config;
    wire_config.magic = wire::THERMAL_GROUP_MAGIC;
    wire_config.version = wire::THERMAL_GROUP_VERSION;
    wire_config.postProcMask = 0x37f;
    wire_config.rectified = 0;
    wire_config.bitsPerPixel = 8;
    wire_config.maxImagers = 6;
    wire_config.imagerEnableMask = 0x3f;
    wire_config.width = 640;
    wire_config.height = 512;

    SecondaryApplicationTestChannel channel;
    channel.config_payload = serialize_secondary_application_payload(wire_config);

    auto config = thermal::query_config(channel);
    ASSERT_TRUE(config);
    ASSERT_TRUE(config->post_proc_mask);
    EXPECT_EQ(*config->post_proc_mask, wire_config.postProcMask);
    config->rectified = true;
    config->bits_per_pixel = 16;
    EXPECT_EQ(thermal::send_config(channel, *config), Status::OK);
    ASSERT_EQ(channel.control_payloads.size(), 3u);

    const auto rectified_control =
        deserialize_secondary_application_payload<wire::ThermalControl>(
            channel.control_payloads[0]);
    ASSERT_TRUE(rectified_control);
    EXPECT_EQ(rectified_control->command,
              wire::THERMAL_CONTROL_SET_RECTIFIED);
    EXPECT_EQ(rectified_control->value, 1u);

    const auto bits_control =
        deserialize_secondary_application_payload<wire::ThermalControl>(
            channel.control_payloads[1]);
    ASSERT_TRUE(bits_control);
    EXPECT_EQ(bits_control->command, wire::THERMAL_CONTROL_SET_BITS_PER_PIXEL);
    EXPECT_EQ(bits_control->value, 16u);

    const auto post_processing_control =
        deserialize_secondary_application_payload<wire::ThermalControl>(
            channel.control_payloads[2]);
    ASSERT_TRUE(post_processing_control);
    EXPECT_EQ(post_processing_control->command,
              wire::THERMAL_CONTROL_SET_POST_PROCESSING);
    EXPECT_EQ(post_processing_control->value, wire_config.postProcMask);

    EXPECT_EQ(thermal::send_config(channel, *config), Status::OK);
    EXPECT_EQ(channel.control_payloads.size(), 6u);

    config->bits_per_pixel = 12;
    EXPECT_THROW(thermal::send_config(channel, *config), std::invalid_argument);
    EXPECT_EQ(channel.control_payloads.size(), 6u);
}

TEST(secondary_application_payload, thermal_calibration_yaml_uses_camera_calibration)
{
    namespace thermal = multisense::secondary_application::thermal;

    const auto calibration = thermal::deserialize_calibration(thermal_calibration_yaml);
    ASSERT_TRUE(calibration);
    EXPECT_FLOAT_EQ(calibration->K[0][0], 530.4502721474282f);
    EXPECT_FLOAT_EQ(calibration->K[0][2], 322.0f);
    EXPECT_FLOAT_EQ(calibration->K[1][1], 530.7201013027634f);
    EXPECT_FLOAT_EQ(calibration->R[2][2], 1.0f);
    EXPECT_FLOAT_EQ(calibration->P[1][2], 258.0f);
    EXPECT_EQ(calibration->distortion_type,
              CameraCalibration::DistortionType::PLUMBBOB);
    ASSERT_EQ(calibration->D.size(), 5u);
    EXPECT_FLOAT_EQ(calibration->D[0], -0.3248406083797826f);
    EXPECT_FLOAT_EQ(calibration->D[4], 0.07023470801529305f);

    std::string opencv_yaml = thermal_calibration_yaml;
    for (const char name : std::array<char, 4>{{'M', 'D', 'R', 'P'}})
    {
        const std::string matrix_key = std::string(1, name) + ":";
        const auto position = opencv_yaml.find(matrix_key);
        ASSERT_NE(position, std::string::npos);
        opencv_yaml.insert(position + matrix_key.size(), " !!opencv-matrix");
    }
    std::size_t data_position = 0;
    while ((data_position = opencv_yaml.find("  data:", data_position)) != std::string::npos)
    {
        opencv_yaml.insert(data_position, "  dt: d\n");
        data_position += std::string("  dt: d\n  data:").size();
    }
    EXPECT_TRUE(thermal::deserialize_calibration(opencv_yaml));

    const auto round_trip =
        thermal::deserialize_calibration(thermal::serialize_calibration(*calibration));
    ASSERT_TRUE(round_trip);
    EXPECT_EQ(round_trip->K, calibration->K);
    EXPECT_EQ(round_trip->R, calibration->R);
    EXPECT_EQ(round_trip->P, calibration->P);
    EXPECT_EQ(round_trip->distortion_type, calibration->distortion_type);
    EXPECT_EQ(round_trip->D, calibration->D);

    EXPECT_FALSE(thermal::deserialize_calibration("M:\n  rows: 3\n  cols: 3\n  data: []\n"));

    CameraCalibration invalid = *calibration;
    invalid.D.pop_back();
    EXPECT_THROW(thermal::serialize_calibration(invalid), std::invalid_argument);
}

TEST(secondary_application_payload, thermal_calibration_get_parses_device_yaml)
{
    namespace thermal = multisense::secondary_application::thermal;
    namespace wire = crl::multisense::details::wire;

    constexpr uint8_t imager_id = 2;
    SecondaryApplicationTestChannel channel;
    const std::string device_calibration =
        "reading blocks ... [OK]\n" + thermal_calibration_yaml;
    channel.config_payload =
        make_thermal_calibration_response(imager_id, true, device_calibration);

    const auto calibration = thermal::get_calibration(channel, imager_id);
    ASSERT_TRUE(calibration);
    EXPECT_FLOAT_EQ(calibration->K[0][0], 530.4502721474282f);
    EXPECT_EQ(calibration->distortion_type,
              CameraCalibration::DistortionType::PLUMBBOB);
    ASSERT_EQ(channel.control_payloads.size(), 2u);

    const auto select = deserialize_secondary_application_payload<wire::ThermalControl>(
        channel.control_payloads[0]);
    ASSERT_TRUE(select);
    EXPECT_EQ(select->command, wire::THERMAL_CONTROL_SELECT_CALIBRATION);
    EXPECT_EQ(select->value, imager_id);

    const auto clear = deserialize_secondary_application_payload<wire::ThermalControl>(
        channel.control_payloads[1]);
    ASSERT_TRUE(clear);
    EXPECT_EQ(clear->command, wire::THERMAL_CONTROL_SELECT_CALIBRATION);
    EXPECT_EQ(clear->value, wire::THERMAL_CALIBRATION_SELECT_NONE);
}

TEST(secondary_application_payload, thermal_calibration_set_serializes_camera_calibration)
{
    namespace thermal = multisense::secondary_application::thermal;
    namespace wire = crl::multisense::details::wire;

    const auto calibration = thermal::deserialize_calibration(thermal_calibration_yaml);
    ASSERT_TRUE(calibration);

    constexpr uint8_t imager_id = 4;
    SecondaryApplicationTestChannel channel;
    EXPECT_EQ(thermal::set_calibration(channel, imager_id, *calibration), Status::OK);
    ASSERT_EQ(channel.stop_requests.size(), 1u);
    ASSERT_EQ(channel.stop_requests.front().size(), 1u);
    EXPECT_EQ(channel.stop_requests.front().front(), DataSource::THERMAL);
    ASSERT_EQ(channel.start_requests.size(), 1u);
    ASSERT_EQ(channel.start_requests.front().size(), 1u);
    EXPECT_EQ(channel.start_requests.front().front(), DataSource::THERMAL);
    ASSERT_EQ(channel.control_payloads.size(), 1u);

    const auto &payload = channel.control_payloads.front();
    const auto control = deserialize_secondary_application_payload<wire::ThermalControl>(payload);
    ASSERT_TRUE(control);
    EXPECT_EQ(control->command, wire::THERMAL_CONTROL_SET_CALIBRATION);
    EXPECT_EQ(control->value, imager_id);

    constexpr std::size_t transfer_offset = wire::ThermalControl::WIRE_SIZE;
    const auto transfer =
        deserialize_secondary_application_payload<wire::ThermalCalibrationTransfer>(
            payload.data() + transfer_offset, payload.size() - transfer_offset);
    ASSERT_TRUE(transfer);
    EXPECT_EQ(transfer->imagerId, imager_id);
    EXPECT_EQ(transfer->chunk, 0u);
    EXPECT_EQ(transfer->chunkCount, 1u);

    constexpr std::size_t yaml_offset =
        wire::ThermalControl::WIRE_SIZE + wire::ThermalCalibrationTransfer::WIRE_SIZE;
    ASSERT_LE(yaml_offset + transfer->chunkLength, payload.size());
    const std::string yaml(reinterpret_cast<const char *>(payload.data() + yaml_offset),
                           transfer->chunkLength);
    EXPECT_EQ(transfer->totalLength, yaml.size());
    EXPECT_NE(yaml.find("D:\n  rows: 1\n  cols: 8\n"), std::string::npos);

    const auto uploaded = thermal::deserialize_calibration(yaml);
    ASSERT_TRUE(uploaded);
    EXPECT_EQ(uploaded->K, calibration->K);
    EXPECT_EQ(uploaded->R, calibration->R);
    EXPECT_EQ(uploaded->P, calibration->P);
    EXPECT_EQ(uploaded->distortion_type, calibration->distortion_type);
    EXPECT_EQ(uploaded->D, calibration->D);
}

TEST(secondary_application_payload, thermal_calibration_set_propagates_restart_errors)
{
    namespace thermal = multisense::secondary_application::thermal;

    const auto calibration = thermal::deserialize_calibration(thermal_calibration_yaml);
    ASSERT_TRUE(calibration);

    SecondaryApplicationTestChannel upload_failure;
    upload_failure.control_status = Status::TIMEOUT;
    EXPECT_EQ(thermal::set_calibration(upload_failure, 0, *calibration), Status::TIMEOUT);
    EXPECT_TRUE(upload_failure.stop_requests.empty());
    EXPECT_TRUE(upload_failure.start_requests.empty());

    SecondaryApplicationTestChannel stop_failure;
    stop_failure.stop_status = Status::TIMEOUT;
    EXPECT_EQ(thermal::set_calibration(stop_failure, 0, *calibration), Status::TIMEOUT);
    ASSERT_EQ(stop_failure.stop_requests.size(), 1u);
    EXPECT_TRUE(stop_failure.start_requests.empty());

    SecondaryApplicationTestChannel start_failure;
    start_failure.start_status = Status::TIMEOUT;
    EXPECT_EQ(thermal::set_calibration(start_failure, 0, *calibration), Status::TIMEOUT);
    ASSERT_EQ(start_failure.stop_requests.size(), 1u);
    ASSERT_EQ(start_failure.start_requests.size(), 1u);
}

TEST(secondary_application_payload, buffer_wrapper_rejects_nonempty_null_view)
{
    EXPECT_THROW(
        BufferWrapper(static_cast<const uint8_t *>(nullptr), 1),
        std::runtime_error);
    EXPECT_NO_THROW(
        BufferWrapper(static_cast<const uint8_t *>(nullptr), 0));
}

TEST(secondary_application_payload, thermal_frame_group_uses_image_views)
{
    namespace thermal = multisense::secondary_application::thermal;
    namespace wire = crl::multisense::details::wire;
    namespace utility = crl::multisense::details::utility;

    constexpr uint16_t width = 2;
    constexpr uint16_t height = 2;
    constexpr uint32_t image_length = width * height * sizeof(uint16_t);
    constexpr uint32_t header_length = wire::ThermalGroupHeader::WIRE_SIZE +
                                       wire::ThermalImageDescriptor::WIRE_SIZE;
    constexpr size_t storage_prefix = 4;

    wire::ThermalGroupHeader header;
    header.magic = wire::THERMAL_GROUP_MAGIC;
    header.version = wire::THERMAL_GROUP_VERSION;
    header.payloadType = wire::THERMAL_PAYLOAD_FRAME_GROUP;
    header.headerLength = header_length;
    header.frameId = 42;
    header.timeSeconds = 10;
    header.timeMicroseconds = 20;
    header.ptpLocked = 1;
    header.numImages = 1;
    header.imagerEnableMask = 0x4;

    wire::ThermalImageDescriptor descriptor;
    descriptor.offset = header_length;
    descriptor.length = image_length;
    descriptor.width = width;
    descriptor.height = height;
    descriptor.bitsPerPixel = 16;
    descriptor.flags = wire::THERMAL_IMAGE_FLAG_RECTIFIED;
    descriptor.imagerId = 2;

    utility::BufferStreamWriter writer(header_length + image_length);
    header.serialize(writer);
    descriptor.serialize(writer);
    const uint16_t pixels[width * height] = {100, 200, 300, 400};
    writer.write(pixels, sizeof(pixels));

    auto mutable_storage = std::make_shared<std::vector<uint8_t>>(
        storage_prefix + writer.tell());
    std::memcpy(mutable_storage->data() + storage_prefix, writer.data(), writer.tell());
    std::shared_ptr<const std::vector<uint8_t>> storage = mutable_storage;
    const BufferWrapper payload(storage, storage_prefix, writer.tell());

    const auto group = thermal::deserialize_frame_group(payload);
    ASSERT_TRUE(group);
    EXPECT_EQ(group->frame_id, 42);
    EXPECT_EQ(group->camera_timestamp,
              TimeT{std::chrono::seconds{10} + std::chrono::microseconds{20}});
    EXPECT_TRUE(group->ptp_locked);
    EXPECT_EQ(group->imager_enable_mask, 0x4u);
    ASSERT_EQ(group->images.size(), 1u);

    const thermal::ThermalImage &thermal_image = group->images.front();
    EXPECT_EQ(thermal_image.imager_id, 2);
    EXPECT_TRUE(thermal_image.rectified);
    const Image &image = thermal_image.image;
    EXPECT_EQ(image.raw_data, storage);
    EXPECT_EQ(image.image_data_offset, storage_prefix + header_length);
    EXPECT_EQ(image.image_data_length, image_length);
    EXPECT_EQ(image.format, Image::PixelFormat::MONO16);
    EXPECT_EQ(image.width, width);
    EXPECT_EQ(image.height, height);
    EXPECT_EQ(image.source, DataSource::THERMAL);
    EXPECT_EQ(image.camera_timestamp, group->camera_timestamp);
    EXPECT_EQ(image.ptp_timestamp, group->camera_timestamp);
    ASSERT_TRUE(image.at<uint16_t>(1, 1));
    EXPECT_EQ(*image.at<uint16_t>(1, 1), 400);
}

//
// Create a disparity image of a circular disk centered in the image
//
Image create_example_disparity_image(const CameraCalibration &left_calibration,
                                     const CameraCalibration &right_calibration,
                                     double obstacle_radius_m,
                                     double obstacle_distance_m,
                                     size_t width,
                                     size_t height)
{
    const double left_fx = left_calibration.P[0][0];
    const double left_cx = left_calibration.P[0][2];
    const double left_fy = left_calibration.P[1][1];
    const double left_cy = left_calibration.P[1][2];

    const double right_fx = right_calibration.P[0][0];
    const double right_cx = right_calibration.P[0][2];
    const double tx = right_calibration.P[0][3] / right_calibration.P[0][0];

    const double obstacle_distance_m2 = obstacle_distance_m * obstacle_distance_m;
    const double obstacle_radius_m2 = obstacle_radius_m * obstacle_radius_m;

    std::vector<uint8_t> data(width * height * sizeof(uint16_t), 0);

    uint16_t* raw_data = reinterpret_cast<uint16_t*>(data.data());

    for (size_t v = 0 ; v < height ; ++v)
    {
        for (size_t u = 0 ; u < width ; ++u)
        {
            // convert pixel to ray
            const double ray_x = (u / left_fx) - (left_cx / left_fx);
            const double ray_y = (v / left_fy) - (left_cy / left_fy);

            // scale ray so that z = obstacle_distance_m and test if we are within the disc radius compute our disparity
            if (((ray_x * ray_x * obstacle_distance_m2) + (ray_y * ray_y * obstacle_distance_m2) ) < obstacle_radius_m2)
            {
                // project into the right image. Note v will be the same
                const double right_u = ((right_fx * ray_x * obstacle_distance_m) + (right_cx * obstacle_distance_m) + (tx * right_fx)) / obstacle_distance_m;

                const uint16_t disparity = static_cast<uint16_t>((static_cast<double>(u) - right_u) * 16.0);

                raw_data[v * width + u] = disparity;
            }
        }
    }

    return Image{std::make_shared<const std::vector<uint8_t>>(data),
                 0,
                 width * height * sizeof(uint16_t),
                 Image::PixelFormat::MONO16,
                 static_cast<int>(width),
                 static_cast<int>(height),
                 {},
                 {},
                 DataSource::LEFT_DISPARITY_RAW,
                 left_calibration};
}

TEST(QMatrix, reproject)
{
    const float fx = 1500.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;
    const float tx = -0.27;

    CameraCalibration left_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    CameraCalibration right_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fx * tx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    QMatrix q{left_calibration, right_calibration};

    // Project a dummy point into the left/right camera
    const double x = 0.5;
    const double y = 1.5;
    const double z = 5.5;

    // Left image
    const double left_u = ((fx * x) + (cx * z)) / z;
    const double left_v = ((fy * y) + (cy * z)) / z;

    // right image
    const double right_u = ((fx * x) + (cx * z) + (tx * fx)) / z;

    const double disparity = left_u - right_u;

    const auto repojected_pt = q.reproject(Pixel{static_cast<size_t>(std::round(left_u)), static_cast<size_t>(std::round(left_v))}, disparity);

    const double epsilon = 1e-2;
    EXPECT_NEAR(x, repojected_pt.x, epsilon);
    EXPECT_NEAR(y, repojected_pt.y, epsilon);
    EXPECT_NEAR(z, repojected_pt.z, epsilon);
}

TEST(QMatrix, matrix)
{
    const float fx = 1500.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;
    const double tx = -0.27;

    // Use double for the product to ensure we get an exact -405.0f
    const float fxtx = static_cast<float>(static_cast<double>(fx) * tx);

    CameraCalibration left_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    CameraCalibration right_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fxtx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    QMatrix q{left_calibration, right_calibration};

    const auto matrix = q.matrix();

    const double expected_fytx = static_cast<double>(fy) * tx;
    const double expected_fxtx = static_cast<double>(fx) * tx;
    const double expected_fycxtx = static_cast<double>(fy) * static_cast<double>(cx) * tx;
    const double expected_fxcytx = static_cast<double>(fx) * static_cast<double>(cy) * tx;
    const double expected_fxfytx = static_cast<double>(fx) * static_cast<double>(fy) * tx;
    const double expected_fycxcxprime = 0.0;

    const double epsilon = 1e-6;

    EXPECT_NEAR(matrix[0][0], expected_fytx, epsilon);
    EXPECT_NEAR(matrix[0][1], 0.0, epsilon);
    EXPECT_NEAR(matrix[0][2], 0.0, epsilon);
    EXPECT_NEAR(matrix[0][3], -expected_fycxtx, epsilon);

    EXPECT_NEAR(matrix[1][0], 0.0, epsilon);
    EXPECT_NEAR(matrix[1][1], expected_fxtx, epsilon);
    EXPECT_NEAR(matrix[1][2], 0.0, epsilon);
    EXPECT_NEAR(matrix[1][3], -expected_fxcytx, epsilon);

    EXPECT_NEAR(matrix[2][0], 0.0, epsilon);
    EXPECT_NEAR(matrix[2][1], 0.0, epsilon);
    EXPECT_NEAR(matrix[2][2], 0.0, epsilon);
    EXPECT_NEAR(matrix[2][3], expected_fxfytx, epsilon);

    EXPECT_NEAR(matrix[3][0], 0.0, epsilon);
    EXPECT_NEAR(matrix[3][1], 0.0, epsilon);
    EXPECT_NEAR(matrix[3][2], -static_cast<double>(fy), epsilon);
    EXPECT_NEAR(matrix[3][3], expected_fycxcxprime, epsilon);
}

TEST(scale_calibration, basic)
{
    const float fx = 1500.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;
    const float tx = -0.27;

    CameraCalibration cal{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fx * tx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    const double scale = 0.5;
    const auto scaled_cal = scale_calibration(cal, scale);

    EXPECT_FLOAT_EQ(scaled_cal.K[0][0], fx * scale);
    EXPECT_FLOAT_EQ(scaled_cal.K[0][2], cx * scale);
    EXPECT_FLOAT_EQ(scaled_cal.K[1][1], fy * scale);
    EXPECT_FLOAT_EQ(scaled_cal.K[1][2], cy * scale);

    EXPECT_FLOAT_EQ(scaled_cal.P[0][0], fx * scale);
    EXPECT_FLOAT_EQ(scaled_cal.P[0][2], cx * scale);
    EXPECT_FLOAT_EQ(scaled_cal.P[0][3], fx * tx * scale);
    EXPECT_FLOAT_EQ(scaled_cal.P[1][1], fy * scale);
    EXPECT_FLOAT_EQ(scaled_cal.P[1][2], cy * scale);
    EXPECT_FLOAT_EQ(scaled_cal.P[1][3], 0.0);

    // Ensure other values are unchanged
    EXPECT_FLOAT_EQ(scaled_cal.K[0][1], cal.K[0][1]);
    EXPECT_FLOAT_EQ(scaled_cal.K[1][0], cal.K[1][0]);
    EXPECT_FLOAT_EQ(scaled_cal.K[2][0], cal.K[2][0]);
    EXPECT_FLOAT_EQ(scaled_cal.K[2][1], cal.K[2][1]);
    EXPECT_FLOAT_EQ(scaled_cal.K[2][2], cal.K[2][2]);
}

TEST(create_depth_image, mono_and_float)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;
    const float tx = -0.27;
    const float aux_tx = -0.033;

    CameraCalibration left_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    CameraCalibration right_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fx * tx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fx * aux_tx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    const double disk_distance_m = 4.0;

    const auto disparity_image = create_example_disparity_image(left_calibration, right_calibration, 3.0, disk_distance_m, 1920, 1200);

    ImageFrame frame{0, {}, {}, StereoCalibration{left_calibration, right_calibration, aux_calibration}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity_image);

    const float invalid = 7000.0;

    const auto float_depth_image = create_depth_image(frame,
                                                      Image::PixelFormat::FLOAT32,
                                                      DataSource::LEFT_DISPARITY_RAW,
                                                      false,
                                                      invalid);

    const auto aux_float_depth_image = create_depth_image(frame,
                                                          Image::PixelFormat::FLOAT32,
                                                          DataSource::LEFT_DISPARITY_RAW,
                                                          true,
                                                          invalid);

    const auto mono16_depth_image = create_depth_image(frame,
                                                       Image::PixelFormat::MONO16,
                                                       DataSource::LEFT_DISPARITY_RAW,
                                                       false,
                                                       invalid);

    ASSERT_TRUE(float_depth_image);
    ASSERT_TRUE(mono16_depth_image);
    ASSERT_TRUE(aux_float_depth_image);

    for (int v = 0 ; v < disparity_image.height ; ++v)
    {
        for (int u = 0 ; u < disparity_image.width ; ++u)
        {
            if (disparity_image.at<uint16_t>(u, v).value() == 0)
            {
                EXPECT_DOUBLE_EQ(float_depth_image->at<float>(u, v).value(), invalid);
                EXPECT_EQ(mono16_depth_image->at<uint16_t>(u, v).value(), invalid);
            }
            else
            {
                EXPECT_DOUBLE_EQ(float_depth_image->at<float>(u, v).value(), disk_distance_m);

                // depths are in mm
                EXPECT_EQ(mono16_depth_image->at<uint16_t>(u, v).value(), static_cast<uint16_t>(disk_distance_m * 1000));

                // compute our aux pixel location for this depth measurement
                const int aux_u = u - static_cast<int>((aux_tx/ tx) * disparity_image.at<uint16_t>(u, v).value() / 16.0);
                EXPECT_EQ(aux_float_depth_image->at<float>(aux_u, v).value(), disk_distance_m);
            }
        }
    }
}

TEST(get_aux_3d_point, basic_tests)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;
    const float tx = -0.27;
    const float aux_tx = -0.033;

    CameraCalibration left_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    CameraCalibration right_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fx * tx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fx * aux_tx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    const double disk_distance_m = 4.0;

    const auto disparity_image = create_example_disparity_image(left_calibration, right_calibration, 3.0, disk_distance_m, 1920, 1200);

    ImageFrame frame{0, {}, {}, StereoCalibration{left_calibration, right_calibration, aux_calibration}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity_image);

    const auto invalid_point = get_aux_3d_point(frame, Pixel{0, 0}, 100, 0.01);

    ASSERT_FALSE(invalid_point);

    const auto valid_point = get_aux_3d_point(frame, Pixel{static_cast<size_t>(cx), static_cast<size_t>(cy)}, 1000, 0.5);

    ASSERT_TRUE(valid_point);

    ASSERT_DOUBLE_EQ(valid_point->z, disk_distance_m);
}

TEST(create_bgr_from_ycbcr420, gray_image)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    const size_t width = 1920;
    const size_t height = 1200;

    const uint8_t val = 42;

    std::vector<uint8_t> y_data(width * height, val);

    // Values of 128 for cb/cr result in 0 values for the corresponding color pixels
    std::vector<uint8_t> cbcr_data(width * height/2, 128);

    const Image y{std::make_shared<const std::vector<uint8_t>>(std::move(y_data)),
                  0,
                  width * height,
                  Image::PixelFormat::MONO8,
                  static_cast<int>(width),
                  static_cast<int>(height),
                  {},
                  {},
                  DataSource::AUX_LUMA_RAW,
                  aux_calibration};

    const Image cbcr{std::make_shared<const std::vector<uint8_t>>(std::move(cbcr_data)),
                     0,
                     width / 2 * height / 2,
                     Image::PixelFormat::MONO16,
                     static_cast<int>(width/2),
                     static_cast<int>(height/2),
                     {},
                     {},
                     DataSource::AUX_CHROMA_RAW,
                     aux_calibration};

    const auto bgr_image = create_bgr_from_ycbcr420(y, cbcr, DataSource::AUX_RAW);

    ASSERT_TRUE(bgr_image);
    ASSERT_EQ(bgr_image->width , static_cast<int>(width));
    ASSERT_EQ(bgr_image->height , static_cast<int>(height));

    for (size_t h = 0 ; h < height ; ++h)
    {
        for (size_t w = 0 ; w < width ; ++w)
        {
            const auto pixel = bgr_image->at<std::array<uint8_t, 3>>(w, h);
            ASSERT_TRUE(pixel);
            ASSERT_EQ(pixel->at(0), val);
            ASSERT_EQ(pixel->at(1), val);
            ASSERT_EQ(pixel->at(2), val);
        }
    }
}

TEST(create_bgr_from_ycbcr420, colors_offsets_and_metadata)
{
    // Ten columns exercise a vector group and a scalar tail. The last row
    // exercises conversion without a second luma row.
    constexpr int width = 10;
    constexpr int height = 3;
    const std::vector<uint8_t> row{0, 16, 128, 255, 0, 16, 128, 255, 1, 255};
    auto y_data = std::make_shared<std::vector<uint8_t>>(7, 0xff);
    for (int h = 0; h < height; ++h)
    {
        y_data->insert(y_data->end(), row.begin(), row.end());
    }
    auto uv_data = std::make_shared<std::vector<uint8_t>>(5, 0xff);
    const std::vector<uint8_t> colors{128, 128, 0, 255, 255, 0, 129, 129, 128, 128};
    uv_data->insert(uv_data->end(), colors.begin(), colors.end());
    uv_data->insert(uv_data->end(), width, 128);

    Image y{y_data, 7, width * height, Image::PixelFormat::MONO8,
            width, height, TimeT{std::chrono::nanoseconds{123}},
            TimeT{std::chrono::nanoseconds{456}}, DataSource::AUX_LUMA_RAW, {}};
    y.calibration.K[0][0] = 123.0f;
    const Image uv{uv_data, 5, 20, Image::PixelFormat::MONO16,
                   width / 2, 2, {}, {}, DataSource::AUX_CHROMA_RAW, {}};
    const std::vector<uint8_t> color_row{
        0, 0, 0, 16, 16, 16, 0, 104, 255, 0, 231, 255, 255, 24, 0,
        255, 40, 0, 130, 127, 129, 255, 254, 255, 1, 1, 1, 255, 255, 255};
    // Fill the final buffer directly to avoid GCC 11's vector::insert overread warning.
    std::vector<uint8_t> expected(width * height * 3);
    auto output = std::copy(color_row.begin(), color_row.end(), expected.begin());
    output = std::copy(color_row.begin(), color_row.end(), output);
    for (const auto value : row)
    {
        output = std::fill_n(output, 3, value);
    }

    const auto bgr = create_bgr_from_ycbcr420(y, uv, DataSource::AUX_RECTIFIED_RAW);
    ASSERT_TRUE(bgr);
    EXPECT_EQ(*bgr->raw_data, expected);
    EXPECT_EQ(bgr->image_data_offset, 0);
    EXPECT_EQ(bgr->image_data_length, expected.size());
    EXPECT_EQ(bgr->format, Image::PixelFormat::BGR8);
    EXPECT_EQ(bgr->width, width);
    EXPECT_EQ(bgr->height, height);
    EXPECT_EQ(bgr->camera_timestamp, y.camera_timestamp);
    EXPECT_EQ(bgr->ptp_timestamp, y.ptp_timestamp);
    EXPECT_EQ(bgr->source, DataSource::AUX_RECTIFIED_RAW);
    EXPECT_EQ(bgr->calibration.K, y.calibration.K);
}

TEST(create_bgr_from_ycbcr420, empty_image)
{
    Image y;
    y.format = Image::PixelFormat::MONO8;
    y.width = 0;
    y.height = 0;
    Image uv;
    uv.format = Image::PixelFormat::MONO16;
    const auto bgr = create_bgr_from_ycbcr420(y, uv, DataSource::AUX_RAW);
    ASSERT_TRUE(bgr);
    EXPECT_TRUE(bgr->raw_data->empty());
}

TEST(create_pointcloud, basic_tests)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;
    const float tx = -0.27;

    CameraCalibration left_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    CameraCalibration right_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, fx * tx}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    const double disk_distance_m = 4.0;

    const auto disparity_image = create_example_disparity_image(left_calibration, right_calibration, 3.0, disk_distance_m, 1920, 1200);

    ImageFrame frame{0, {}, {}, StereoCalibration{left_calibration, right_calibration, std::nullopt}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity_image);

    const auto point_cloud = create_pointcloud(frame, disk_distance_m + 3.0);

    ASSERT_TRUE(point_cloud);
    ASSERT_TRUE(!point_cloud->cloud.empty());

    for (const auto &point : point_cloud->cloud)
    {
        EXPECT_TRUE(point.z == disk_distance_m);
    }

    const auto point_cloud_empty = create_pointcloud(frame, disk_distance_m - 0.1);

    ASSERT_TRUE(point_cloud_empty);
    ASSERT_TRUE(point_cloud_empty->cloud.empty());
}

TEST(to_string, status)
{
    EXPECT_EQ(to_string(Status::OK), "OK");
    EXPECT_EQ(to_string(Status::TIMEOUT), "TIMEOUT");
    EXPECT_EQ(to_string(Status::INTERNAL_ERROR), "ERROR");
    EXPECT_EQ(to_string(Status::FAILED), "FAILED");
    EXPECT_EQ(to_string(Status::UNSUPPORTED), "UNSUPPORTED");
    EXPECT_EQ(to_string(Status::UNKNOWN), "UNKNOWN");
    EXPECT_EQ(to_string(Status::EXCEPTION), "EXCEPTION");
    EXPECT_EQ(to_string(Status::UNINITIALIZED), "UNINITIALIZED");
    EXPECT_EQ(to_string(Status::INCOMPLETE_APPLICATION), "INCOMPLETE_APPLICATION");
    EXPECT_EQ(to_string(Status::BUSY), "BUSY");
    EXPECT_EQ(to_string(static_cast<Status>(999)), "UNKNOWN");
}

TEST(to_string, data_source)
{
    EXPECT_EQ(to_string(DataSource::UNKNOWN), "UNKNOWN");
    EXPECT_EQ(to_string(DataSource::ALL), "ALL");
    EXPECT_EQ(to_string(DataSource::LEFT_MONO_RAW), "LEFT");
    EXPECT_EQ(to_string(DataSource::RIGHT_MONO_RAW), "RIGHT");
    EXPECT_EQ(to_string(DataSource::LEFT_MONO_COMPRESSED), "LEFT_COMPRESSED");
    EXPECT_EQ(to_string(DataSource::RIGHT_MONO_COMPRESSED), "RIGHT_COMPRESSED");
    EXPECT_EQ(to_string(DataSource::SECONDARY_APPLICATION_0), "SECONDARY_APPLICATION_0");
    EXPECT_EQ(to_string(DataSource::SECONDARY_APPLICATION_5), "SECONDARY_APPLICATION_5");
    EXPECT_EQ(to_string(DataSource::THERMAL), "THERMAL");
    EXPECT_EQ(to_string(DataSource::LEFT_RECTIFIED_RAW), "LEFT_RECTIFIED");
    EXPECT_EQ(to_string(DataSource::RIGHT_RECTIFIED_RAW), "RIGHT_RECTIFIED");
    EXPECT_EQ(to_string(DataSource::LEFT_RECTIFIED_COMPRESSED), "LEFT_RECTIFIED_COMPRESSED");
    EXPECT_EQ(to_string(DataSource::RIGHT_RECTIFIED_COMPRESSED), "RIGHT_RECTIFIED_COMPRESSED");
    EXPECT_EQ(to_string(DataSource::LEFT_DISPARITY_RAW), "DISPARITY");
    EXPECT_EQ(to_string(DataSource::LEFT_DISPARITY_COMPRESSED), "DISPARITY_COMPRESSED");
    EXPECT_EQ(to_string(DataSource::AUX_COMPRESSED), "AUX_COMPRESSED");
    EXPECT_EQ(to_string(DataSource::AUX_RECTIFIED_COMPRESSED), "AUX_RECTIFIED_COMPRESSED");
    EXPECT_EQ(to_string(DataSource::AUX_LUMA_RAW), "AUX_LUMA");
    EXPECT_EQ(to_string(DataSource::AUX_LUMA_RECTIFIED_RAW), "AUX_LUMA_RECTIFIED");
    EXPECT_EQ(to_string(DataSource::AUX_CHROMA_RAW), "AUX_CHROMA");
    EXPECT_EQ(to_string(DataSource::AUX_CHROMA_RECTIFIED_RAW), "AUX_CHROMA_RECTIFIED");
    EXPECT_EQ(to_string(DataSource::AUX_RAW), "AUX");
    EXPECT_EQ(to_string(DataSource::AUX_RECTIFIED_RAW), "AUX_RECTIFIED");
    EXPECT_EQ(to_string(DataSource::COST_RAW), "COST");
    EXPECT_EQ(to_string(DataSource::IMU), "IMU");
    EXPECT_EQ(to_string(DataSource::LEFT_ORB_FEATURES), "LEFT_ORB");
    EXPECT_EQ(to_string(DataSource::RIGHT_ORB_FEATURES), "RIGHT_ORB");
    EXPECT_EQ(to_string(DataSource::AUX_ORB_FEATURES), "AUX_ORB");
    EXPECT_EQ(to_string(DataSource::LEFT_RECTIFIED_ORB_FEATURES), "LEFT_RECTIFIED_ORB");
    EXPECT_EQ(to_string(DataSource::RIGHT_RECTIFIED_ORB_FEATURES), "RIGHT_RECTIFIED_ORB");
    EXPECT_EQ(to_string(DataSource::AUX_RECTIFIED_ORB_FEATURES), "AUX_RECTIFIED_ORB");
    EXPECT_EQ(to_string(static_cast<DataSource>(0xFFFFFFFF)), "UNKNOWN");
}

TEST(write_image, unsupported_extension)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10, 0);
    Image img{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              100,
              Image::PixelFormat::MONO8,
              10,
              10,
              {},
              {},
              DataSource::LEFT_MONO_RAW,
              aux_calibration};

    const auto path = std::filesystem::temp_directory_path() / "test.unsupported";
    EXPECT_FALSE(write_image(img, path));
}

TEST(write_image, pgm_mono8)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10, 128);
    Image img{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              100,
              Image::PixelFormat::MONO8,
              10,
              10,
              {},
              {},
              DataSource::LEFT_MONO_RAW,
              aux_calibration};

    const auto path = std::filesystem::temp_directory_path() / "test.pgm";
    EXPECT_TRUE(write_image(img, path));
    std::filesystem::remove(path);
}

TEST(write_image, pgm_mono16)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10 * 2, 128);
    Image img{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              200,
              Image::PixelFormat::MONO16,
              10,
              10,
              {},
              {},
              DataSource::LEFT_DISPARITY_RAW,
              aux_calibration};

    const auto path = std::filesystem::temp_directory_path() / "test.pgm";
    EXPECT_TRUE(write_image(img, path));
    std::filesystem::remove(path);
}

TEST(write_image, ppm_bgr8)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10 * 3, 128);
    Image img{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              300,
              Image::PixelFormat::BGR8,
              10,
              10,
              {},
              {},
              DataSource::LEFT_MONO_RAW,
              aux_calibration};

    const auto path = std::filesystem::temp_directory_path() / "test.ppm";
    EXPECT_TRUE(write_image(img, path));
    std::filesystem::remove(path);
}

TEST(write_image, unhandled_format)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10 * 4, 128);
    Image img{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              400,
              Image::PixelFormat::FLOAT32,
              10,
              10,
              {},
              {},
              DataSource::LEFT_MONO_RAW,
              aux_calibration};

    const auto path = std::filesystem::temp_directory_path() / "test.ppm";
    EXPECT_FALSE(write_image(img, path));
    std::filesystem::remove(path);
}

TEST(write_image, invalid_file_path)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10, 128);
    Image img{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              100,
              Image::PixelFormat::MONO8,
              10,
              10,
              {},
              {},
              DataSource::LEFT_MONO_RAW,
              aux_calibration};

    EXPECT_FALSE(write_image(img, "/invalid_path_that_does_not_exist/test.pgm"));
}

TEST(create_depth_image, missing_disparity)
{
    ImageFrame frame{0, {}, {}, {}, {}, {}, {}, {}, {}, {}};
    EXPECT_FALSE(create_depth_image(frame, Image::PixelFormat::FLOAT32, DataSource::LEFT_DISPARITY_RAW, false, 0.0));
}

TEST(create_depth_image, invalid_disparity_format)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration cal{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10, 0);
    Image disparity{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              100,
              Image::PixelFormat::MONO8, // Should be MONO16
              10,
              10,
              {},
              {},
              DataSource::LEFT_DISPARITY_RAW,
              cal};

    ImageFrame frame{0, {}, {}, StereoCalibration{cal, cal, std::nullopt}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity);

    EXPECT_FALSE(create_depth_image(frame, Image::PixelFormat::FLOAT32, DataSource::LEFT_DISPARITY_RAW, false, 0.0));
}

TEST(create_depth_image, missing_aux_calib)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration cal{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    auto disparity = create_example_disparity_image(cal, cal, 3.0, 4.0, 10, 10);
    ImageFrame frame{0, {}, {}, StereoCalibration{cal, cal, std::nullopt}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity);

    EXPECT_FALSE(create_depth_image(frame, Image::PixelFormat::FLOAT32, DataSource::LEFT_DISPARITY_RAW, true, 0.0));
}

TEST(create_depth_image, unsupported_depth_format)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration cal{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    auto disparity = create_example_disparity_image(cal, cal, 3.0, 4.0, 10, 10);
    ImageFrame frame{0, {}, {}, StereoCalibration{cal, cal, cal}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity);

    EXPECT_FALSE(create_depth_image(frame, Image::PixelFormat::BGR8, DataSource::LEFT_DISPARITY_RAW, false, 0.0));
}

TEST(get_aux_3d_point, missing_disparity)
{
    ImageFrame frame{0, {}, {}, {}, {}, {}, {}, {}, {}, {}};
    EXPECT_FALSE(get_aux_3d_point(frame, Pixel{0, 0}, 100, 0.01));
}

TEST(get_aux_3d_point, invalid_disparity_format)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration cal{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    std::vector<uint8_t> data(10 * 10, 0);
    Image disparity{std::make_shared<const std::vector<uint8_t>>(data),
              0,
              100,
              Image::PixelFormat::MONO8, // Should be MONO16
              10,
              10,
              {},
              {},
              DataSource::LEFT_DISPARITY_RAW,
              cal};

    ImageFrame frame{0, {}, {}, StereoCalibration{cal, cal, cal}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity);

    EXPECT_FALSE(get_aux_3d_point(frame, Pixel{0, 0}, 100, 0.01));
}

TEST(get_aux_3d_point, missing_aux_calib)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration cal{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    auto disparity = create_example_disparity_image(cal, cal, 3.0, 4.0, 10, 10);
    ImageFrame frame{0, {}, {}, StereoCalibration{cal, cal, std::nullopt}, {}, {}, {}, {}, {}, {}};
    frame.add_image(disparity);

    EXPECT_FALSE(get_aux_3d_point(frame, Pixel{0, 0}, 100, 0.01));
}

TEST(create_bgr_from_ycbcr420, invalid_formats)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    const size_t width = 100;
    const size_t height = 100;

    std::vector<uint8_t> y_data(width * height, 42);
    std::vector<uint8_t> cbcr_data(width * height/2, 128);

    Image y_valid{std::make_shared<const std::vector<uint8_t>>(y_data),
                  0, width * height, Image::PixelFormat::MONO8,
                  static_cast<int>(width), static_cast<int>(height), {}, {}, DataSource::AUX_LUMA_RAW, aux_calibration};
    Image y_invalid{std::make_shared<const std::vector<uint8_t>>(y_data),
                  0, width * height, Image::PixelFormat::MONO16, // INVALID
                  static_cast<int>(width), static_cast<int>(height), {}, {}, DataSource::AUX_LUMA_RAW, aux_calibration};

    Image cbcr_valid{std::make_shared<const std::vector<uint8_t>>(cbcr_data),
                     0, width / 2 * height / 2, Image::PixelFormat::MONO16,
                     static_cast<int>(width/2), static_cast<int>(height/2), {}, {}, DataSource::AUX_CHROMA_RAW, aux_calibration};
    Image cbcr_invalid{std::make_shared<const std::vector<uint8_t>>(cbcr_data),
                     0, width / 2 * height / 2, Image::PixelFormat::MONO8, // INVALID
                     static_cast<int>(width/2), static_cast<int>(height/2), {}, {}, DataSource::AUX_CHROMA_RAW, aux_calibration};

    EXPECT_FALSE(create_bgr_from_ycbcr420(y_invalid, cbcr_valid, DataSource::AUX_RAW));
    EXPECT_FALSE(create_bgr_from_ycbcr420(y_valid, cbcr_invalid, DataSource::AUX_RAW));
}

TEST(create_bgr_image, not_ycbcr)
{
    ImageFrame frame{0, {}, {}, {}, {}, {}, {}, {}, {}, {}};
    frame.aux_color_encoding = ColorImageEncoding::NONE;
    EXPECT_FALSE(create_bgr_image(frame, DataSource::AUX_RAW));
}

TEST(create_bgr_image, invalid_output_source)
{
    ImageFrame frame{0, {}, {}, {}, {}, {}, {}, {}, {}, {}};
    frame.aux_color_encoding = ColorImageEncoding::YCBCR420;
    EXPECT_FALSE(create_bgr_image(frame, DataSource::LEFT_MONO_RAW));
}

TEST(create_bgr_image, missing_images)
{
    ImageFrame frame{0, {}, {}, {}, {}, {}, {}, {}, {}, {}};
    frame.aux_color_encoding = ColorImageEncoding::YCBCR420;
    EXPECT_FALSE(create_bgr_image(frame, DataSource::AUX_RAW));
    EXPECT_FALSE(create_bgr_image(frame, DataSource::AUX_RECTIFIED_RAW));
}

TEST(create_bgr_image, valid_images)
{
    const float fx = 1000.0;
    const float fy = 1000.0;
    const float cx = 960.0;
    const float cy = 600.0;

    CameraCalibration aux_calibration{
        {{{fx, 0.0, cx}, {0.0, fy, cy}, {0.0, 0.0, 1.0}}},
        {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
        {{{fx, 0.0, cx, 0.0}, {0.0, fy, cy, 0.0}, {0.0, 0.0, 1.0, 0.0}}},
        CameraCalibration::DistortionType::NONE,
        {}};

    const size_t width = 100;
    const size_t height = 100;

    std::vector<uint8_t> y_data(width * height, 42);
    std::vector<uint8_t> cbcr_data(width * height/2, 128);

    Image y_valid{std::make_shared<const std::vector<uint8_t>>(y_data),
                  0, width * height, Image::PixelFormat::MONO8,
                  static_cast<int>(width), static_cast<int>(height), {}, {}, DataSource::AUX_LUMA_RECTIFIED_RAW, aux_calibration};

    Image cbcr_valid{std::make_shared<const std::vector<uint8_t>>(cbcr_data),
                     0, width / 2 * height / 2, Image::PixelFormat::MONO16,
                     static_cast<int>(width/2), static_cast<int>(height/2), {}, {}, DataSource::AUX_CHROMA_RECTIFIED_RAW, aux_calibration};

    ImageFrame frame{0, {}, {}, StereoCalibration{aux_calibration, aux_calibration, aux_calibration}, {}, {}, {}, {}, {}, {}};
    frame.aux_color_encoding = ColorImageEncoding::YCBCR420;
    frame.add_image(y_valid);
    frame.add_image(cbcr_valid);

    EXPECT_TRUE(create_bgr_image(frame, DataSource::AUX_RECTIFIED_RAW));
}
