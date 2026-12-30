// PGI-140 on the existing JAKAZuRobot session. Protocol and settings from
// integration/demo/src/jaka_driver/{src/pgi140_gripper.cpp,src/rc_ctrl_node.cpp}.
// No login, pin changes, VOUT changes, fault reset, retries or actuator cleanup.
#include <JAKAZuRobot.h>
#include <array>
#include <cmath>
#include <cstdint>

namespace {
using Frame = std::array<uint8_t, 8>;
constexpr Frame command(unsigned reg, unsigned value) {
    Frame frame{1, 6, uint8_t(reg >> 8), uint8_t(reg), uint8_t(value >> 8), uint8_t(value), 0, 0};
    uint16_t crc = 0xffff;
    for (int i = 0; i < 6; ++i) {
        crc ^= frame[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xa001u : 0u);
    }
    frame[6] = uint8_t(crc);
    frame[7] = uint8_t(crc >> 8);
    return frame;
}
// PGI manual examples from jaka_driver/test/pgi140_protocol_test.cpp.
static_assert(command(0x0100, 1)[6] == 0x49 && command(0x0100, 1)[7] == 0xf6);
static_assert(command(0x0101, 30)[6] == 0x59 && command(0x0101, 30)[7] == 0xfe);
static_assert(command(0x0103, 500)[6] == 0x78 && command(0x0103, 500)[7] == 0x21);
static_assert(command(0x0104, 50)[6] == 0x48 && command(0x0104, 50)[7] == 0x22);

constexpr int channel = 1;  // RS485L, AI pins
constexpr int field_count = 11;
int read_config(JAKAZuRobot& robot, int* values) {
    int enabled = -1, voltage = -1, pin = -1, mode = -1;
    ModRtuComm comm{channel,-1,-1,-1,-1,-1};
    if (int rc = robot.get_tio_vout_param(&enabled, &voltage)) return rc;
    if (int rc = robot.get_tio_pin_mode(2, &pin)) return rc;
    if (int rc = robot.get_rs485_chn_mode(channel, &mode)) return rc;
    if (int rc = robot.get_rs485_chn_comm(&comm)) return rc;
    bool match = enabled == 1 && voltage == 0 && pin == 1 && mode == 0 &&
        comm.chn_id == channel && comm.slaveId == 1 && comm.baudrate == 115200 &&
        comm.databit == 8 && comm.stopbit == 1 && comm.parity == 78;
    const int data[field_count]{enabled, voltage, pin, mode, comm.chn_id, comm.slaveId,
        comm.baudrate, comm.databit, comm.stopbit, comm.parity, int(match)};
    for (int i = 0; i < field_count; ++i) values[i] = data[i];
    return 0;
}

// Standalone, unloaded checks only. Never send during servo, a running program
// or a queued move. Do not clear any cabinet condition to make a command pass.
int check_idle(JAKAZuRobot& robot) {
    int sim=-1;
    if (int rc = robot.get_sim_enable(&sim, 0)) return rc;
    if (sim != 0) return -7015;
    RobotStatus s{};
    MotionStatus m{};
    m.queue=m.active_queue=m.queue_full=m.paused=m.isOnLimit=m.isInEstop=m.isInCollision=-1;
    BOOL servo = -1, force = -1;
    ProgramState program = PROGRAM_PAUSED;
    char loaded[256]{'?'};
    if (int rc = robot.is_in_servomove(&servo, 0)) return rc;
    if (int rc = robot.get_ft_ctrl_mode(&force)) return rc;
    if (int rc = robot.get_program_state(&program)) return rc;
    if (int rc = robot.get_loaded_program(loaded, 255)) return rc;
    if (int rc = robot.get_motion_status(&m)) return rc;
    if (int rc = robot.get_robot_status(&s)) return rc;
    if (servo || force || program != PROGRAM_IDLE || loaded[0] ||
        m.inpos != 1 || m.queue || m.active_queue || m.queue_full || m.paused ||
        m.isOnLimit || m.isInEstop || m.isInCollision || s.is_socket_connect != 1 ||
        s.powered_on != 1 || s.enabled != 1 || s.inpos != 1 || s.errcode ||
        s.emergency_stop || s.protective_stop || s.on_soft_limit || s.drag_status)
        return -7012;
    for (const auto& joint : s.robot_monitor_data.jointMonitorData)
        if (!std::isfinite(joint.instVel) || std::abs(joint.instVel) > 1e-6) return -7012;
    return 0;
}
} // namespace

extern "C" int pgi_read(void* handle, int* values, int count) noexcept {
    if (!handle || !values || count != field_count) return -7010;
    try { return read_config(*static_cast<JAKAZuRobot*>(handle), values); }
    catch (...) { return -7013; }
}

// Getter only. The cabinet's configured signal table has no device timestamp
// or reply sequence. Do not update the polling frequency, add signals, issue
// raw commands, or infer success from the last value cached by the cabinet.
// Keep the vendor's SignInfo ABI private, exposing only numeric metadata.
extern "C" int pgi_feedback(void* handle, int* rows, int size, int* count) noexcept {
    constexpr int capacity = 256, columns = 5;
    if (!handle || !rows || !count || size != capacity * columns) return -7010;
    *count = 0;
    try {
        auto& robot = *static_cast<JAKAZuRobot*>(handle);
        std::array<SignInfo, capacity> signals{};
        // The installed V2.3.2dev expects a nonzero capacity on entry.
        int n = capacity;
        if (int rc = robot.get_rs485_signal_info(signals.data(), &n)) return rc;
        if (n < 0 || n > capacity) return -7014;
        for (int i = 0; i < n; ++i) {
            const auto& sig = signals[i];
            int* row = rows + i * columns;
            row[0] = sig.chn_id;
            row[1] = sig.sig_type;
            row[2] = sig.sig_addr;
            row[3] = sig.value;
            row[4] = sig.frequency;
        }
        *count = n;
        return 0;
    } catch (...) { return -7013; }
}

extern "C" int pgi_write_v2(void* handle, int reg, int value, int unloaded, int initialized,
                            int* evidence) noexcept {
    if (!evidence) return -7010;
    evidence[0]=evidence[1]=0;
    if (!handle || unloaded != 1) return -7010;
    const bool valid = (reg == 0x100 && value == 1 && initialized == 0) ||
                       (reg == 0x101 && value >= 20 && value <= 100 && initialized == 1) ||
                       (reg == 0x104 && value >= 1 && value <= 100 && initialized == 1) ||
                       (reg == 0x103 && value >= 0 && value <= 1000 && initialized == 1);
    if (!valid) return -7010;
    try {
        auto& robot = *static_cast<JAKAZuRobot*>(handle);
        int values[field_count]{};
        evidence[0]=1;
        if (int rc = read_config(robot, values)) return rc;
        if (!values[10]) return -7011;
        evidence[0]=2;
        if (int rc = check_idle(robot)) return rc;
        auto frame = command(reg, value);
        evidence[0]=3;
        evidence[1]=1;
        return robot.send_tio_rs_command(channel, frame.data(), int(frame.size()));
    } catch (...) { return -7013; }
}
