#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "telemetry.pb.h"

#include <cstddef>
#include <cstdint>

namespace quadrille::telemetry
{

/** @name The ids of the messages */
///@{
constexpr std::uint32_t CONFIG_ID = 17;      ///< telemetry.Config
constexpr std::uint32_t DESCRIPTION_ID = 18; ///< telemetry.Description
constexpr std::uint32_t SAMPLES_ID = 19;     ///< telemetry.Samples
///@}

/** @brief The most groups a drone has: the groups of a row are a mask of 32 bits */
constexpr std::size_t MAX_GROUPS = 32;

/** @brief The most channels a group has: a sample of as many fits a record alone */
constexpr std::size_t MAX_CHANNELS = 75;

/** @brief The channels of a group in one part of its description: a part fits one record */
constexpr std::size_t CHANNELS_PER_PART = 3;

/** @brief The size of the name of a channel, in characters: a choice */
constexpr std::size_t NAME_SIZE = 16;

/** @brief The size of the unit of a channel, in characters: a choice */
constexpr std::size_t UNIT_SIZE = 8;

/** @brief The size of the path of a group, in characters, a choice: `root`, or names of
 *         [a-z0-9_-] joined by dots */
constexpr std::size_t PATH_SIZE = 32;

/** @brief The most entries a configuration has */
constexpr std::size_t MAX_CONFIG_ENTRIES = 32;

/** @brief The entries of a configuration in one message */
constexpr std::size_t CONFIG_ENTRIES_PER_PART = 4;

/** @brief The size of the rows in a record, in bytes */
constexpr std::size_t ROWS_SIZE = 160;

/** @brief The most bytes the time of the first row of a record takes: a difference of 0 */
constexpr std::size_t FIRST_TIME_MAX_SIZE = 1;

/** @brief The most bytes the mask of the groups of a row takes: a varint of MAX_GROUPS bits */
constexpr std::size_t MASK_MAX_SIZE = 5;

/** @brief The bytes of the count of a channel in a row */
constexpr std::size_t CHANNEL_COUNT_SIZE = sizeof(std::int16_t);

static_assert(FIRST_TIME_MAX_SIZE + MASK_MAX_SIZE + (CHANNEL_COUNT_SIZE * MAX_CHANNELS) <=
                  ROWS_SIZE,
              "a sample of MAX_CHANNELS channels must fit a record alone");

/** @brief The size of each of the two queues of samples of the drone, in bytes */
constexpr std::size_t SAMPLE_QUEUE_SIZE = 1152;

/** @brief The highest rate of a group, in Hz */
constexpr std::uint32_t MAX_RATE_HZ = 65'535;

// The sizes above are those of telemetry.options, and the ids those of the generated messages.
static_assert(sizeof(telemetry_Samples::rows.bytes) == ROWS_SIZE,
              "telemetry.options: Samples.rows max_size must be ROWS_SIZE");
static_assert(sizeof(telemetry_Description::channels) / sizeof(telemetry_Channel) ==
                  CHANNELS_PER_PART,
              "telemetry.options: Description.channels max_count must be CHANNELS_PER_PART");
static_assert(sizeof(telemetry_Channel::name) == NAME_SIZE + 1,
              "telemetry.options: Channel.name max_size must be NAME_SIZE + 1");
static_assert(sizeof(telemetry_Channel::unit) == UNIT_SIZE + 1,
              "telemetry.options: Channel.unit max_size must be UNIT_SIZE + 1");
static_assert(sizeof(telemetry_Description::path) == PATH_SIZE + 1,
              "telemetry.options: Description.path max_size must be PATH_SIZE + 1");
static_assert(sizeof(telemetry_ConfigEntry::path) == PATH_SIZE + 1,
              "telemetry.options: ConfigEntry.path max_size must be PATH_SIZE + 1");
static_assert(sizeof(telemetry_Config::entries) / sizeof(telemetry_ConfigEntry) ==
                  CONFIG_ENTRIES_PER_PART,
              "telemetry.options: Config.entries max_count must be CONFIG_ENTRIES_PER_PART");
static_assert(nanopb::MessageDescriptor<telemetry_Config>::msgid() == CONFIG_ID,
              "telemetry.options: Config msgid must be CONFIG_ID");
static_assert(nanopb::MessageDescriptor<telemetry_Description>::msgid() == DESCRIPTION_ID,
              "telemetry.options: Description msgid must be DESCRIPTION_ID");
static_assert(nanopb::MessageDescriptor<telemetry_Samples>::msgid() == SAMPLES_ID,
              "telemetry.options: Samples msgid must be SAMPLES_ID");

// Each message fits the payload of a record of the reliable delivery.
static_assert(telemetry_Config_size <= datalink::RELIABLE_PAYLOAD_SIZE,
              "a Config must fit the payload of a reliable record");
static_assert(telemetry_Description_size <= datalink::RELIABLE_PAYLOAD_SIZE,
              "a Description must fit the payload of a reliable record");
static_assert(telemetry_Samples_size <= datalink::RELIABLE_PAYLOAD_SIZE,
              "a Samples must fit the payload of a reliable record");

} // namespace quadrille::telemetry
