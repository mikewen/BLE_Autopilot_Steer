# BLE_Autopilot_Steer

Firmware for the AC6329 BLE MCU used in a marine autopilot steering system.  
The firmware reads GPS and magnetic sensor data, controls a DC linear steering motor, and streams navigation and sensor data to an Android or iPhone app over BLE.

This project is optimized for low-latency BLE communication and simple external motor driver integration on resource-constrained hardware.

---

# 🚀 Features

- AC6329 BLE firmware
- BLE communication with Android / iOS autopilot app
- GPS parsing and BLE forwarding
- Raw MMC5603 magnetometer streaming
- DC linear motor steering control
- Rudder / shaft position feedback support
- Lightweight packet protocol with sequence counter
- GPIO-based H-bridge motor control

---

# 🧭 System Overview

## MCU
- AC6329 BLE SoC

## Sensors
- MMC5603 3-axis magnetometer
- GPS receiver over UART

## Motor Control
- DC linear actuator / steering motor
- Direction control using GPIO
- Timed motor pulse steering

## Wireless
- BLE packet streaming to Android/iPhone app

---

# 📡 BLE Packet Protocol

The BLE packet header format is compatible with the existing Android autopilot application.

## MMC5603 Raw Magnetometer Packet

### Packet Layout

| Byte | Field | Description |
|---|---|---|
| 0 | Header | `0xA5` |
| 1 | Sequence | Rolling packet counter |
| 2-10 | Raw Magnetometer Data | X/Y/Z 24-bit raw values |

### Packet Size
- 11 bytes total

### Firmware Example

```c
#define RAW_DATA_LEN         9      // X, Y, Z as 24-bit each

volatile uint8_t mmc5603_raw[RAW_DATA_LEN];

static u8 ble_pkt[11];

static void pack_ble_packet()
{
    ble_pkt[0] = 0xA5;
    ble_pkt[1] = ble_seq++;

    // Copy raw MMC5603 bytes into BLE packet
    for (int i = 0; i < RAW_DATA_LEN; i++) {
        ble_pkt[2 + i] = mmc5603_raw[i];
    }
}
```

---

# 🛰 GPS Forwarding

The firmware reads GPS data from UART and forwards parsed navigation information to the mobile application over BLE.

Typical data includes:
- Latitude / Longitude
- Speed
- Course over ground
- GPS heading
- RTK heading (if available)

The BLE packet structure matches the existing Android/iOS autopilot app protocol for compatibility.

---

# ⚙️ Motor Control

The firmware drives a DC steering motor using two GPIO pins connected to an external motor driver or H-bridge.

## GPIO Mapping

| GPIO | Function |
|---|---|
| `PA0` | Motor Direction A |
| `PB7` | Motor Direction B |

## Steering Command Format

| Byte | Field |
|---|---|
| 0 | Command |
| 1 | Direction (`'L'` or `'R'`) |
| 2 | Steering Power / Duration |

## Motor Control Logic

```c
// Parse a 3-byte ae03 command buffer and drive motor
static int parse_motor_cmd(const u8 *buf, u16 buf_size, motor_cmd_t *out)
{
    if (buf_size < CMD_PACKET_LEN) {
        log_info("cmd too short: %u bytes (need %u)\n",
                 buf_size,
                 CMD_PACKET_LEN);
        return -1;
    }

    out->cmd         = buf[0];
    out->side        = buf[1];
    out->steer_value = buf[2];

    if (buf[1] == 'L') {
        gpio_direction_output(IO_PORTA_00, 1);
        gpio_direction_output(IO_PORTB_07, 0);

    } else if (buf[1] == 'R') {
        gpio_direction_output(IO_PORTA_00, 0);
        gpio_direction_output(IO_PORTB_07, 1);
    }

    u16 motorRunTime = out->steer_value * 100;

    sys_timeout_add(NULL, stopMotor, motorRunTime);

    return 0;
}
```

---

# 📱 Mobile App Integration

The firmware is designed to work with a custom Android/iPhone autopilot application.

Supported features:
- Real-time compass display
- GPS navigation
- Heading visualization
- Autopilot steering control
- BLE telemetry streaming

---

# 🔧 Intended Hardware

- AC6329 development board
- MMC5603 magnetometer
- UART GPS module
- Linear actuator or DC steering motor
- External H-bridge or motor driver

---

# 📌 Project Status

Active development.

Current focus:
- BLE reliability improvements
- GPS packet optimization
- Motor PID steering control
- Rudder feedback integration
- Autopilot control loop tuning