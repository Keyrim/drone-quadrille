// flight-controller, board variant: the flight software on the flight controller board. Its logs
// go to RTT, and to the backend through the Wi-Fi module, by the reliable delivery, and so does its
// telemetry. imu reads the GY-86 and baro the BMP581 on the I2C1 bus they share, rc listens to the
// iBUS receiver on UART4, attitude takes the samples of imu, power reads the voltage of the battery
// in the telemetry of the ESC, on USART2; each publishes to telemetry. At each sample, attitude
// gives four thrusts to motor, which esc sends by DShot. flight takes the commands of rc: THE ARM
// SWITCH OF THE RADIO TURNS THE MOTORS, as it arms the drone. Disarmed, motor keeps them cut, and
// esc sends only stops. hmi shows the state of flight on the LED of the board, by the sequences of
// led.

#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/types/attitude_event.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/services/bmp581_backend.hpp"
#include "baro/services/null_baro_listener.hpp"
#include "baro/types/baro_event.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/stm32f405/hardware_identity.hpp"
#include "datalink/stm32f405/usart1_link.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_sink.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "esc/services/esc_manager.hpp"
#include "esc/services/esc_report_line.hpp"
#include "esc/stm32f405/tim3_dshot_backend.hpp"
#include "flight/services/abs_flight_listener.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_manager.hpp"
#include "flight/services/null_flight_listener.hpp"
#include "flight/types/flight_event.hpp"
#include "hmi/services/hmi_manager.hpp"
#include "i2c/services/i2c_bus_port.hpp"
#include "i2c/services/shared_i2c_bus.hpp"
#include "i2c/stm32f405/i2c1_bus.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/stm32f405/drone_imu_config.hpp"
#include "imu/stm32f405/pa15_data_ready.hpp"
#include "imu/types/imu_event.hpp"
#include "led/services/led_manager.hpp"
#include "led/stm32f405/gpio_led_backend.hpp"
#include "led/stm32f405/led_pin.hpp"
#include "led/types/led_event.hpp"
#include "motor/services/motor_manager.hpp"
#include "motor/stm32f405/drone_motor_config.hpp"
#include "power/services/power_manager.hpp"
#include "power/types/power_event.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/services/ibus_backend.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/types/rc_event.hpp"
#include "telemetry/services/datalink_telemetry.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/processor_telemetry.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/types/telemetry_event.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/stm32f405/usart_port.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/critical_section.hpp>
#include <act_os/thread.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace
{

/** @brief The nodes the table holds: the backend, the gateway, and room to spare */
constexpr std::size_t NODES = 16;
constexpr std::size_t NEIGHBOURS = 1; ///< The UART has one other end: the gateway
/** @brief The DATA in flight on the link layer: the window of its one neighbour */
constexpr std::size_t IN_FLIGHT = quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The frames queued for the thread: a window of DATA of the gateway, and the ACK of a
 *         window of its own */
constexpr std::size_t RECEIVED = 2 * quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The lines kept while the backend is not heard, or has not acknowledged them */
constexpr std::size_t KEPT_LINES = 64;
/** @brief The blocks of samples kept while the backend is not heard, or has not acknowledged them:
 *         18 KB, 17 ms at a megabyte a second */
constexpr std::size_t TELEMETRY_BLOCKS = 12;
/** @brief The places of the records of descriptions kept the same way */
constexpr std::size_t DESCRIPTION_SLOTS = 4;
/** @brief The time between two publications of the counters of datalink and of the processor */
constexpr TickType_t COUNTERS_PERIOD = pdMS_TO_TICKS(100);
/** @brief The publications of the counters between two looks at the frames of the ESC lost, those
 * of a second: a warning at each one, in a fault that lasts, would fill the lines kept */
constexpr std::uint32_t BEATS_PER_LOOK = pdMS_TO_TICKS(1000) / COUNTERS_PERIOD;
static_assert(BEATS_PER_LOOK > 0);

/** @brief The tasks whose share of the processor is published: every one that runs, by the name it
 *         is started with; the idle one, by that of FreeRTOSConfig.h */
constexpr std::array<const char *, 12> TASKS{"timers",
                                             "imu",
                                             "attitude",
                                             "datalink",
                                             "rc",
                                             "flight",
                                             "baro",
                                             "power",
                                             "telemetry",
                                             "start",
                                             "led",
                                             "idle"};

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of imu: the highest below the thread of the timers, so that
 *         its next read starts on time (ADR-0007) */
constexpr UBaseType_t IMU_PRIORITY = configMAX_PRIORITIES - 2U;

/** @brief The size of the stack of the object of imu, in bytes */
constexpr std::size_t IMU_STACK_BYTES = 4096;

/** @brief The priority of the object of attitude, the control loop: below imu, whose samples wake
 *         it */
constexpr UBaseType_t ATTITUDE_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The size of the stack of the object of attitude, in bytes */
constexpr std::size_t ATTITUDE_STACK_BYTES = 4096;

/** @brief The priority of the object of datalink, which also reads its UART: below the control
 *         loop. What comes by the UART can wait for it */
constexpr UBaseType_t DATALINK_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The size of the stack of the object of datalink, in bytes: 4 KB, as the task of
 *         datalink had before it */
constexpr std::size_t DATALINK_STACK_BYTES = 4096;

/** @brief The priority of the object of rc: that of datalink, below the control loop */
constexpr UBaseType_t RC_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The size of the stack of the object of rc, in bytes */
constexpr std::size_t RC_STACK_BYTES = 4096;

/** @brief The priority of the object of flight: that of rc, which posts to it, below the control
 *         loop */
constexpr UBaseType_t FLIGHT_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The size of the stack of the object of flight, in bytes */
constexpr std::size_t FLIGHT_STACK_BYTES = 4096;

/** @brief The priority of the object of baro: that of datalink, below the control loop */
constexpr UBaseType_t BARO_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The size of the stack of the object of baro, in bytes */
constexpr std::size_t BARO_STACK_BYTES = 4096;

/** @brief The priority of the object of power: below datalink, as telemetry. The voltage is
 *         watched, nothing flies by it */
constexpr UBaseType_t POWER_PRIORITY = configMAX_PRIORITIES - 5U;

/** @brief The size of the stack of the object of power, in bytes */
constexpr std::size_t POWER_STACK_BYTES = 4096;

/** @brief The pin of the LED of the state of the drone */
constexpr quadrille::led::LedPin LED_PIN = quadrille::led::LedPin::PC13;

/** @brief The priority of the object of led: the lowest. On a processor that has no time left, the
 *         LED is the first to stop, and shows it */
constexpr UBaseType_t LED_PRIORITY = configMAX_PRIORITIES - 6U;

/** @brief The size of the stack of the object of led, in bytes */
constexpr std::size_t LED_STACK_BYTES = 1024;

/** @brief The priority of the object of telemetry: below datalink, which its passes send
 *         through */
constexpr UBaseType_t TELEMETRY_PRIORITY = configMAX_PRIORITIES - 5U;

/** @brief The size of the stack of the object of telemetry, in bytes: 3 KB, of which 1.7 KB used,
 *         measured on the board with the groups of the four components */
constexpr std::size_t TELEMETRY_STACK_BYTES = 3072;

/** @brief The depth of the stack of the start-up task, in words: 4 KB. It starts datalink,
 *         telemetry, esc, motor, imu, baro, led, hmi, flight, rc, attitude and power. What it
 * leaves free on the board is in docs/architecture/components/telemetry.md */
constexpr std::size_t START_STACK_DEPTH = 1024;

/** @brief The priority of the start-up task: below the object of datalink, which may run its first
 *         turn while the task adds the sink of the ground */
constexpr UBaseType_t START_PRIORITY = configMAX_PRIORITIES - 5U;

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts, but datalink, which needs the identity of the board, the sink of the ground,
// which needs datalink started, telemetry, and the managers of the components: the start-up task
// makes them in their place. The object of a manager is made before the manager, which posts
// to it.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::TimeManager timeManager;
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
/** @brief The one manager of the board, given for both clocks */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
std::array<std::uint8_t, quadrille::datalink::Usart1Link::RECEIVE_RING_SIZE> uartReceiveRing{};
std::array<std::uint8_t, quadrille::datalink::Usart1Link::SEND_RING_SIZE> uartSendRing{};
quadrille::uart::UsartPort uartPort{
    quadrille::uart::UsartId::USART_1, QUADRILLE_DATALINK_UART_BAUD, uartReceiveRing, uartSendRing};
quadrille::datalink::Usart1Link uartLink{uartPort};
act::ao::ActiveObject<quadrille::datalink::DatalinkWakeUp,
                      quadrille::datalink::DatalinkManager::QUEUE_CAPACITY>
    datalinkThread;
act::os::ThreadStack<DATALINK_STACK_BYTES> datalinkStack;
quadrille::datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
/** @brief Made by the start-up task, once the identity is read */
std::optional<quadrille::datalink::DatalinkManager> datalinkManager;
quadrille::datalink::ReliableSenderBuffers<1, KEPT_LINES> lines;
/** @brief Made by the start-up task, once datalink is started */
std::optional<quadrille::diag::GroundLogSink> groundSink;
quadrille::datalink::BulkBuffers<TELEMETRY_BLOCKS, 0> sampleBlocks;
quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
act::ao::ActiveObject<quadrille::telemetry::TelemetryEvent,
                      quadrille::telemetry::TelemetryManager::QUEUE_CAPACITY>
    telemetryThread;
act::os::ThreadStack<TELEMETRY_STACK_BYTES> telemetryStack;
quadrille::datalink::ReliableReceiverBuffers<NODES> configStreams;
/** @brief Made by the start-up task, once the sink of the ground is added */
std::optional<quadrille::datalink::BulkLane> samples;
std::optional<quadrille::telemetry::DatalinkTelemetryUplink> uplink;
std::optional<quadrille::telemetry::TelemetryManager> telemetryManager;
std::optional<quadrille::telemetry::DatalinkTelemetry> datalinkTelemetry;
std::optional<quadrille::telemetry::ProcessorTelemetry> processorTelemetry;
/** @brief The tasks of TASKS, found once they are started; null, one that is not */
std::array<TaskHandle_t, TASKS.size()> taskHandles{};
std::optional<quadrille::telemetry::TelemetryConfigReceiver> configReceiver;
quadrille::esc::Tim3DshotBackend escBackend;
static_assert(0 < quadrille::esc::EscReportLine::RECEIVE_RING_SIZE &&
                  quadrille::esc::EscReportLine::RECEIVE_RING_SIZE <=
                      quadrille::uart::UsartPort::MAX_RING_SIZE,
              "the receive ring of a port is not empty, and moved by one transfer of the DMA");
std::array<std::uint8_t, quadrille::esc::EscReportLine::RECEIVE_RING_SIZE> escReceiveRing{};
// An empty send ring: the telemetry line is only listened to.
quadrille::uart::UsartPort escPort{quadrille::uart::UsartId::USART_2,
                                   quadrille::esc::EscReportLine::BAUD,
                                   escReceiveRing,
                                   std::span<std::uint8_t>{}};
quadrille::esc::EscReportLine escReportLine{escPort, escBackend};
/** @brief Made by the start-up task, first of the components, as motor */
std::optional<quadrille::esc::EscManager> escManager;
std::optional<quadrille::motor::MotorManager> motorManager;
/** @brief Whether escBackend is started, and its frames lost can be looked at */
bool isEscStarted{false};
std::uint32_t loggedLateFrames{0}; ///< The late frames of the ESC logged last
std::uint32_t loggedDmaErrors{0};  ///< The errors of the DMA of the ESC logged last
quadrille::i2c::I2c1Bus i2cBus;
// The section of the arbiter: its own, never the one of the bus.
act::os::CriticalSection i2cGuard;
quadrille::i2c::SharedI2cBus sharedI2cBus{i2cBus, i2cGuard};
// imu takes the first port, so that it goes first when both want the bus.
quadrille::i2c::I2cBusPort imuPort{sharedI2cBus};
quadrille::i2c::I2cBusPort baroPort{sharedI2cBus};
act::ao::ActiveObject<quadrille::flight::FlightEvent,
                      quadrille::flight::FlightManager::QUEUE_CAPACITY>
    flightThread;
act::os::ThreadStack<FLIGHT_STACK_BYTES> flightStack;
/** @brief The listener of attitude; made by the start-up task, once motor is started */
std::optional<quadrille::flight::FlightInbox> flightInbox;
quadrille::attitude::ComplementaryFilter attitudeFilter;
act::ao::ActiveObject<quadrille::attitude::AttitudeEvent,
                      quadrille::attitude::AttitudeManager::QUEUE_CAPACITY>
    attitudeThread;
act::os::ThreadStack<ATTITUDE_STACK_BYTES> attitudeStack;
/** @brief Made by the start-up task, once the bus is set up, as the managers below */
std::optional<quadrille::attitude::AttitudeManager> attitudeManager;
quadrille::imu::Pa15DataReady imuDataReady;
quadrille::imu::Gy86Backend imuBackend{imuPort, imuDataReady};
act::ao::ActiveObject<quadrille::imu::ImuEvent, quadrille::imu::ImuManager::QUEUE_CAPACITY>
    imuThread;
act::os::ThreadStack<IMU_STACK_BYTES> imuStack;
std::optional<quadrille::imu::ImuManager> imuManager;
quadrille::baro::Bmp581Backend baroBackend{baroPort};
quadrille::baro::NullBaroListener baroListener;
act::ao::ActiveObject<quadrille::baro::BaroEvent, quadrille::baro::BaroManager::QUEUE_CAPACITY>
    baroThread;
act::os::ThreadStack<BARO_STACK_BYTES> baroStack;
std::optional<quadrille::baro::BaroManager> baroManager;
quadrille::led::GpioLedBackend ledBackend{LED_PIN};
act::ao::ActiveObject<quadrille::led::LedEvent, quadrille::led::LedManager::QUEUE_CAPACITY>
    ledThread;
act::os::ThreadStack<LED_STACK_BYTES> ledStack;
quadrille::led::LedManager ledManager{clocks, ledThread, ledBackend};
quadrille::hmi::HmiManager hmiManager{ledManager};
/** @brief The listener of flight when the LED cannot show its state */
quadrille::flight::NullFlightListener nullFlightListener;
std::optional<quadrille::flight::FlightManager> flightManager;
/** @brief The listeners of rc, flight alone, set once it is started */
std::array<quadrille::rc::AbsRcListener *, 1> rcListeners{};
static_assert(0 < quadrille::rc::IbusBackend::RECEIVE_RING_SIZE &&
                  quadrille::rc::IbusBackend::RECEIVE_RING_SIZE <=
                      quadrille::uart::UsartPort::MAX_RING_SIZE,
              "the receive ring of a port is not empty, and moved by one transfer of the DMA");
std::array<std::uint8_t, quadrille::rc::IbusBackend::RECEIVE_RING_SIZE> rcReceiveRing{};
// An empty send ring: the receiver is only listened to.
quadrille::uart::UsartPort rcPort{quadrille::uart::UsartId::UART_4,
                                  quadrille::rc::IbusBackend::BAUD,
                                  rcReceiveRing,
                                  std::span<std::uint8_t>{}};
quadrille::rc::IbusBackend rcBackend{rcPort};
act::ao::ActiveObject<quadrille::rc::RcEvent, quadrille::rc::RcManager::QUEUE_CAPACITY> rcThread;
act::os::ThreadStack<RC_STACK_BYTES> rcStack;
std::optional<quadrille::rc::RcManager> rcManager;
act::ao::ActiveObject<quadrille::power::PowerEvent, quadrille::power::PowerManager::QUEUE_CAPACITY>
    powerThread;
act::os::ThreadStack<POWER_STACK_BYTES> powerStack;
std::optional<quadrille::power::PowerManager> powerManager;
std::array<StackType_t, START_STACK_DEPTH> startStack{};
StaticTask_t startTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief The one link of the board: the UART towards the gateway of the Wi-Fi module */
const std::array<quadrille::datalink::LinkConfig, 1> links{
    {{.link = &uartLink, .bulk = &uartLink, .timing = quadrille::datalink::UART_TIMING}}};

/** @brief What startComponents() answers */
enum class StartComponentsResult : std::uint8_t
{
    OK,          ///< The bus is set up, and the eight managers and the six objects are started; led
                 ///< and hmi too, or their failure is logged
    NO_ESC,      ///< esc did not start, nor did motor, attitude, imu, baro, flight, rc and power
    NO_MOTOR,    ///< motor did not start, nor did attitude, imu, baro, flight, rc and power
    NO_I2C_BUS,  ///< The I2C1 bus is not set up: no attitude, imu, baro, flight, rc and power
    NO_ATTITUDE, ///< attitude did not start, nor did imu, baro, flight, rc and power
    NO_IMU,      ///< imu did not start, nor did baro, flight, rc and power
    NO_BARO,     ///< baro did not start, nor did flight, rc and power
    NO_FLIGHT,   ///< flight did not start, nor did rc and power
    NO_RC,       ///< rc did not start, nor did power
    NO_POWER,    ///< power did not start: everything else did
};

/**
 * @brief Start led, then its object, then hmi, which has none, each once the one before succeeded
 *        (CPP-21)
 * @return What takes the state of flight: hmi, or, when one of them did not start, its reason
 *         logged, a listener that does nothing: without its LED, the drone flies
 */
[[nodiscard]] quadrille::flight::AbsFlightListener &startHmi()
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    if (!ledManager.init())
    {
        logger.error() << "led did not start: the LED does not show the state of the drone";
        return nullFlightListener;
    }
    ledThread.start(ledManager, {.name = "led", .priority = LED_PRIORITY, .stack = ledStack});
    if (!hmiManager.init())
    {
        logger.error() << "hmi did not start: the LED does not show the state of the drone";
        return nullFlightListener;
    }
    return hmiManager;
}

/**
 * @brief Start esc, then motor, which have no object, set the I2C1 bus up, then start attitude,
 *        then its object, then imu and baro the same way, then led and hmi (startHmi()), then
 *        flight, rc and power, each then its object, each once the one before succeeded (CPP-21),
 *        but flight, which starts without led and hmi too
 * @note A sensor, a radio or an ESC that does not answer is no failure: its component watches it
 *       from its thread.
 * @param parent The node of telemetry that attitude, imu, baro, flight, rc and power make their
 *        nodes under, before the first configuration of telemetry is applied
 * @return OK, or the first step that failed, its reason logged; what started before runs on
 */
[[nodiscard]] StartComponentsResult startComponents(quadrille::telemetry::TelemetryNode &parent)
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();

    // The motors first: their lines are held at stop before a sensor or the radio can fail.
    quadrille::esc::EscManager &esc = escManager.emplace(diagManager, escBackend, escReportLine);
    if (!esc.init())
    {
        logger.error() << "esc did not start: no esc, no motor, no attitude, no sensor, "
                          "no flight, no rc";
        return StartComponentsResult::NO_ESC;
    }
    isEscStarted = true;
    quadrille::motor::MotorManager &motor =
        motorManager.emplace(diagManager, esc, quadrille::motor::DRONE_MOTOR_CONFIG);
    if (!motor.init())
    {
        logger.error() << "motor did not start: no motor, no attitude, no sensor, no flight, "
                          "no rc";
        return StartComponentsResult::NO_MOTOR;
    }

    if (i2cBus.init() != quadrille::i2c::I2c1Bus::InitResult::OK)
    {
        logger.error() << "the clock of APB1 does not allow the I2C fast mode: no attitude, no "
                          "sensor, no flight, no rc";
        return StartComponentsResult::NO_I2C_BUS;
    }

    // The inbox of flight before attitude, whose listener it is. flight itself is made after: it
    // needs attitude.
    quadrille::flight::FlightInbox &inbox = flightInbox.emplace(motor, flightThread);

    // attitude before imu, whose listener it is.
    quadrille::attitude::AttitudeManager &attitude =
        attitudeManager
            .emplace(clocks, diagManager, parent, motor, attitudeFilter, attitudeThread, inbox);
    if (!attitude.init())
    {
        logger.error() << "attitude did not start: no attitude, no sensor, no flight, no rc";
        return StartComponentsResult::NO_ATTITUDE;
    }
    attitudeThread.start(
        attitude,
        {.name = "attitude", .priority = ATTITUDE_PRIORITY, .stack = attitudeStack});

    quadrille::imu::ImuManager &imu = imuManager.emplace(clocks,
                                                         diagManager,
                                                         parent,
                                                         imuThread,
                                                         imuBackend,
                                                         attitude,
                                                         quadrille::imu::DRONE_IMU_CONFIG);
    if (!imu.init())
    {
        logger.error() << "imu did not start: no imu, no baro, no flight, no rc";
        return StartComponentsResult::NO_IMU;
    }
    imuThread.start(imu, {.name = "imu", .priority = IMU_PRIORITY, .stack = imuStack});

    quadrille::baro::BaroManager &baro =
        baroManager.emplace(clocks, diagManager, parent, baroThread, baroBackend, baroListener);
    if (!baro.init())
    {
        logger.error() << "baro did not start: no baro, no flight, no rc";
        return StartComponentsResult::NO_BARO;
    }
    baroThread.start(baro, {.name = "baro", .priority = BARO_PRIORITY, .stack = baroStack});

    // hmi before flight, and flight before rc, each the listener of the next.
    quadrille::flight::FlightManager &flight =
        flightManager.emplace(clocks, diagManager, parent, attitude, motor, inbox, startHmi());
    if (!flight.init())
    {
        logger.error() << "flight did not start: no flight, no rc";
        return StartComponentsResult::NO_FLIGHT;
    }
    // Before rc, whose first frame may post.
    flightThread.start(flight,
                       {.name = "flight", .priority = FLIGHT_PRIORITY, .stack = flightStack});

    rcListeners = {&flight};
    quadrille::rc::RcManager &rc =
        rcManager.emplace(clocks, diagManager, parent, rcThread, rcBackend, rcListeners);
    if (!rc.init())
    {
        logger.error() << "rc did not start: no rc";
        return StartComponentsResult::NO_RC;
    }
    rcThread.start(rc, {.name = "rc", .priority = RC_PRIORITY, .stack = rcStack});

    // Last: what cannot start for the voltage stops nothing that flies.
    quadrille::power::PowerManager &power =
        powerManager.emplace(clocks, diagManager, parent, powerThread, esc);
    if (!power.init())
    {
        logger.error() << "power did not start: no battery voltage";
        return StartComponentsResult::NO_POWER;
    }
    powerThread.start(power, {.name = "power", .priority = POWER_PRIORITY, .stack = powerStack});
    return StartComponentsResult::OK;
}

/**
 * @brief Read the identity of the board, start datalink over its UART, then its object, add the
 *        sink of the ground to diag, then start telemetry, then its object, then the components
 *        (startComponents()), then receive the configuration of telemetry, each once the one
 *        before succeeded (CPP-21)
 * @note On a failure, logs on RTT what stays on the board. datalink, then its object, are stopped
 *       when the sink or telemetry is not started. When a component other than power is not
 *       started, what started runs on, and the configuration of telemetry is not received. Without
 *       power, the program starts, with no voltage of the battery.
 */
void startProgram()
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    quadrille::datalink::NodeIdentity self{};
    if (quadrille::datalink::readHardwareIdentity(quadrille::datalink::NodeType::FLIGHT_CONTROLLER,
                                                  self) !=
        quadrille::datalink::ReadIdentityResult::OK)
    {
        logger.error() << "no start number, the RNG gave no word: the lines stay on the board";
        return;
    }

    quadrille::datalink::DatalinkManager &datalink = datalinkManager.emplace(clocks,
                                                                             timeManager,
                                                                             diagManager,
                                                                             datalinkThread,
                                                                             links,
                                                                             self,
                                                                             buffers.storage());
    if (!datalink.init())
    {
        logger.error() << "datalink did not start: the lines stay on the board";
        return;
    }
    datalinkThread.start(
        datalink,
        {.name = "datalink", .priority = DATALINK_PRIORITY, .stack = datalinkStack});

    // The lines go to the backend too, kept until it acknowledges them.
    quadrille::diag::GroundLogSink &sink = groundSink.emplace(clocks, datalink, lines.storage());
    if (diagManager.addSink(sink) != quadrille::diag::DiagManager::AddSinkResult::OK)
    {
        datalink.stop();
        datalinkThread.stop();
        logger.error() << "the sink of the ground is not added: the lines stay on the board";
        return;
    }

    // The telemetry: its samples go to the backend by the bulk lane, its descriptions through a
    // sender, and its configuration comes back through a receiver.
    quadrille::telemetry::DatalinkTelemetryUplink &telemetryUplink =
        uplink.emplace(datalink,
                       samples.emplace(datalink, sampleBlocks.storage()),
                       descriptionSlots.storage());
    quadrille::telemetry::TelemetryManager &telemetry = telemetryManager.emplace(clocks,
                                                                                 diagManager,
                                                                                 telemetryThread,
                                                                                 telemetryUplink,
                                                                                 self.start,
                                                                                 TELEMETRY_BLOCKS);
    if (!telemetry.init())
    {
        datalink.stop();
        datalinkThread.stop();
        logger.error() << "telemetry did not start: the records stay on the board";
        return;
    }
    telemetryThread.start(
        telemetry,
        {.name = "telemetry", .priority = TELEMETRY_PRIORITY, .stack = telemetryStack});
    // The groups are made before the configuration can come, which refuses a group made after.
    datalinkTelemetry.emplace(telemetry.root(), links.size());
    processorTelemetry.emplace(telemetry.root(), TASKS);
    const StartComponentsResult started = startComponents(telemetry.root());
    // Without power, only the voltage is missing: the rest is sent.
    if (started != StartComponentsResult::OK && started != StartComponentsResult::NO_POWER)
    {
        // With no receiver of the configuration, no group is ever turned on.
        logger.error() << "the configuration of telemetry is not received: no telemetry is sent";
        return;
    }
    std::ranges::transform(TASKS, taskHandles.begin(), &xTaskGetHandle);
    configReceiver.emplace(datalink, telemetry, diagManager, configStreams.streams());
    logger.info() << "flight-controller-board started, identity "
                  << quadrille::datalink::NodeIdText{self.id}.text();
}

/** @brief Publish the counters of datalink, once telemetry is started */
void publishCounters()
{
    if (!datalinkTelemetry.has_value() || !datalinkManager.has_value() || !groundSink.has_value() ||
        !samples.has_value())
    {
        return;
    }
    datalinkTelemetry->publish(clocks.logical.now(),
                               datalinkManager->counters(),
                               groundSink->counters(),
                               samples->counters());
}

/** @brief Publish what each task took of the processor, once telemetry is started */
void publishProcessor()
{
    if (!processorTelemetry.has_value())
    {
        return;
    }
    // Read one after the other, not at one instant: a switch in between moves a few microseconds
    // from a task to another.
    std::array<std::uint32_t, TASKS.size()> runTimes{};
    std::ranges::transform(taskHandles, runTimes.begin(), [](TaskHandle_t task) {
        return task == nullptr ? 0U : ulTaskGetRunTimeCounter(task);
    });
    processorTelemetry->publish(clocks.logical.now(), portGET_RUN_TIME_COUNTER_VALUE(), runTimes);
}

/** @brief Log how many frames of the ESC were lost since the start, late ones and errors of the
 *         DMA apart, when one of the two has changed since the last look, once esc is started. For
 *         the same loss, esc logs `send failed` at the next command, which attitude sends at each
 *         of its turns; but this log alone gives the counts, and which of the two happened */
void followLostFrames()
{
    if (!isEscStarted)
    {
        return;
    }
    const std::uint32_t lateFrames = escBackend.lateFrames();
    const std::uint32_t dmaErrors = escBackend.dmaErrors();
    if (lateFrames == loggedLateFrames && dmaErrors == loggedDmaErrors)
    {
        return;
    }
    loggedLateFrames = lateFrames;
    loggedDmaErrors = dmaErrors;
    diagManager.rootLogger().warning() << "lost frames since the start: " << lateFrames << " late, "
                                       << dmaErrors << " cut by an error of the DMA";
}

/** @brief The start-up task: starts the program (startProgram()), then, for ever, publishes the
 *         counters of datalink and of the processor and, once a second, follows the frames of the
 * ESC lost, while the threads of the objects and of the timers run */
void startTask(void * /*unused*/)
{
    startProgram();
    std::uint32_t beats = 0;
    for (;;)
    {
        vTaskDelay(COUNTERS_PERIOD);
        publishCounters();
        publishProcessor();
        ++beats;
        if (beats % BEATS_PER_LOOK == 0)
        {
            followLostFrames();
        }
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). datalink is started by the start-up task, as the speed check of the board starts
    // it. The timers before the scheduler: their calls come once it runs.
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    xTaskCreateStatic(&startTask,
                      "start",
                      START_STACK_DEPTH,
                      nullptr,
                      START_PRIORITY,
                      startStack.data(),
                      &startTaskBuffer);
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    for (;;)
    {
    }
}
