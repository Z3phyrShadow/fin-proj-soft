import time
import glob
import serial

# --- Port configuration -------------------------------------------------
# STM32 Nucleo appears as /dev/ttyACM* through USB serial.
# Do NOT use /dev/ttyS0 since that is the Pi GPIO UART.
SERIAL_PORT = None          # manually set port if needed
BAUD_RATE   = 9600
# ------------------------------------------------------------------------

def _find_nucleo_port():
    """Find the first connected Nucleo serial port."""
    if SERIAL_PORT:
        return SERIAL_PORT

    candidates = sorted(glob.glob('/dev/ttyACM*'))

    if not candidates:
        raise OSError(
            "No Nucleo USB port found. "
            "Check USB connection and board power."
        )

    return candidates[0]

# Command header byte
cmd_header = 0x5A

# UART command codes
cmd_code = {
    'GET_FW_VER':                   0x01,
    'GET_PAN_TILT_STEP_ANGLE':      0x08,
    'GET_PAN_TILT_CURR_ANGLE':      0x09,
    'SET_PAN_TILT_ROTATE_ANGLE':    0x0A,
    'GET_AIMING_DISTANCE':          0x0F,
    'SET_SEARCHLIGHT_PWM':          0x10
}

# Expected response data lengths
cmd_params_length = {
    'GET_FW_VER':                  15,
    'GET_PAN_TILT_STEP_ANGLE':      4,
    'GET_PAN_TILT_CURR_ANGLE':      4,
    'SET_PAN_TILT_ROTATE_ANGLE':    4,
    'GET_AIMING_DISTANCE':          1,
    'SET_SEARCHLIGHT_PWM':          1
}

# ACK packet structure constants
ack_header = 0x5A
ack_header_index = 0
ack_code_index = 1
ack_data_base_index = 2
ack_header_code_checksum_length = 3

# ACK status/error codes
ack_code = {
    0x00: 'SUCCESS',
    0x01: 'ERR__INVALID_UART_CMD_CODE',
    0x02: 'ERR__INVALID_UART_CMD_CHECKSUM',
    0x10: 'ERR__MMA845X_COMM_FAIL',
    0x11: 'ERR__TILT_MOTOR_STEP_INIT_FAIL',
    0x12: 'ERR__TILT_ENDSTOP_REACHED',
    0x13: 'ERR__PAN_MOTOR_STEP_INIT_FAIL'
}

# Global serial object
orcas_serial = None


def init():
    """Initialize serial communication with ORCAS board."""
    global orcas_serial

    port = _find_nucleo_port()

    print(f"Connecting on {port} at {BAUD_RATE} baud")

    # Open serial connection
    orcas_serial = serial.Serial(
        port=port,
        baudrate=BAUD_RATE,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=1
    )

    if orcas_serial.is_open:

        # Build GET_FW_VER command packet
        data_to_send = bytearray([
            cmd_header,
            cmd_code['GET_FW_VER']
        ])

        # Append checksum
        checksum = sum(data_to_send) & 0xFF
        data_to_send.append(checksum)

        # Send command
        orcas_serial.write(data_to_send)

        # Read response
        received_data = orcas_serial.read(
            cmd_params_length['GET_FW_VER'] +
            ack_header_code_checksum_length
        )

        # Validate response length
        if len(received_data) == (
            cmd_params_length['GET_FW_VER'] +
            ack_header_code_checksum_length
        ):

            # Validate checksum
            checksum = sum(received_data[:-1]) & 0xFF

            if checksum == received_data[-1]:

                # Validate ACK header
                if received_data[ack_header_index] == ack_header:

                    # Check ACK status
                    if received_data[ack_code_index] == 0x00:

                        # Extract firmware version string
                        data_str = ''.join(
                            chr(b)
                            for b in received_data[
                                ack_data_base_index:
                                ack_data_base_index +
                                cmd_params_length['GET_FW_VER']
                            ]
                        )

                        print(f"Firmware version: {data_str}")
                        return 0

                    else:
                        print(
                            ack_code.get(
                                received_data[ack_code_index],
                                'Unknown Error'
                            )
                        )

                else:
                    print("Invalid ACK header")

            else:
                print("Invalid checksum")

        else:
            print("Invalid ACK length")

        orcas_serial.close()
        return -1

    else:
        print("Serial port not open")
        return -1


def get_pan_tilt_step_angle():
    """Get motor step angle for pan and tilt."""
    global orcas_serial

    if orcas_serial and orcas_serial.is_open:

        # Send request packet
        data_to_send = bytearray([
            cmd_header,
            cmd_code['GET_PAN_TILT_STEP_ANGLE']
        ])

        checksum = sum(data_to_send) & 0xFF
        data_to_send.append(checksum)

        orcas_serial.write(data_to_send)

        # Read response
        received_data = orcas_serial.read(
            cmd_params_length['GET_PAN_TILT_STEP_ANGLE'] +
            ack_header_code_checksum_length
        )

        if len(received_data) == (
            cmd_params_length['GET_PAN_TILT_STEP_ANGLE'] +
            ack_header_code_checksum_length
        ):

            checksum = sum(received_data[:-1]) & 0xFF

            if checksum == received_data[-1]:

                if received_data[ack_header_index] == ack_header:

                    if received_data[ack_code_index] == 0x00:

                        # Convert received bytes into angles
                        angle_pan = (
                            (
                                received_data[ack_data_base_index] << 8
                            ) |
                            received_data[ack_data_base_index + 1]
                        ) / 1000

                        angle_tilt = (
                            (
                                received_data[ack_data_base_index + 2] << 8
                            ) |
                            received_data[ack_data_base_index + 3]
                        ) / 1000

                        return 0, angle_pan, angle_tilt

                    else:
                        print(
                            ack_code.get(
                                received_data[ack_code_index],
                                'Unknown Error'
                            )
                        )

    return -1, 0, 0


def get_pan_tilt_curr_angle():
    """Read current pan and tilt angles."""
    global orcas_serial

    if orcas_serial and orcas_serial.is_open:

        data_to_send = bytearray([
            cmd_header,
            cmd_code['GET_PAN_TILT_CURR_ANGLE']
        ])

        checksum = sum(data_to_send) & 0xFF
        data_to_send.append(checksum)

        orcas_serial.write(data_to_send)

        received_data = orcas_serial.read(
            cmd_params_length['GET_PAN_TILT_CURR_ANGLE'] +
            ack_header_code_checksum_length
        )

        if len(received_data) == (
            cmd_params_length['GET_PAN_TILT_CURR_ANGLE'] +
            ack_header_code_checksum_length
        ):

            checksum = sum(received_data[:-1]) & 0xFF

            if checksum == received_data[-1]:

                if received_data[ack_header_index] == ack_header:

                    if received_data[ack_code_index] == 0x00:

                        # Decode signed pan angle
                        pan_angle = (
                            (received_data[2] << 8) |
                            received_data[3]
                        )

                        if pan_angle > 0x8000:
                            pan_angle -= 0x10000

                        pan_angle /= 10.0

                        # Decode signed tilt angle
                        tilt_angle = (
                            (received_data[4] << 8) |
                            received_data[5]
                        )

                        if tilt_angle > 0x8000:
                            tilt_angle -= 0x10000

                        tilt_angle /= 10.0

                        return 0, pan_angle, tilt_angle

    return -1, 0, 0


def set_pan_tilt_rotate_angle(pan_angle, tilt_angle):
    """Rotate pan/tilt motors to desired angles."""
    global orcas_serial

    if orcas_serial and orcas_serial.is_open:

        # Convert float angles to integer format
        pan = round(pan_angle * 10)
        tilt = round(tilt_angle * 10)

        # Build command packet
        data_to_send = bytearray([
            cmd_header,
            cmd_code['SET_PAN_TILT_ROTATE_ANGLE'],
            (pan >> 8) & 0xFF,
            pan & 0xFF,
            (tilt >> 8) & 0xFF,
            tilt & 0xFF
        ])

        checksum = sum(data_to_send) & 0xFF
        data_to_send.append(checksum)

        orcas_serial.write(data_to_send)

        # Read ACK
        received_data = orcas_serial.read(
            ack_header_code_checksum_length
        )

        if len(received_data) == ack_header_code_checksum_length:

            checksum = sum(received_data[:-1]) & 0xFF

            if checksum == received_data[-1]:

                if received_data[ack_header_index] == ack_header:

                    if received_data[ack_code_index] == 0x00:
                        return 0

    return -1


def get_aiming_distance():
    """Read measured target distance."""
    global orcas_serial

    if orcas_serial and orcas_serial.is_open:

        data_to_send = bytearray([
            cmd_header,
            cmd_code['GET_AIMING_DISTANCE']
        ])

        checksum = sum(data_to_send) & 0xFF
        data_to_send.append(checksum)

        orcas_serial.write(data_to_send)

        received_data = orcas_serial.read(
            cmd_params_length['GET_AIMING_DISTANCE'] +
            ack_header_code_checksum_length
        )

        if len(received_data) == (
            cmd_params_length['GET_AIMING_DISTANCE'] +
            ack_header_code_checksum_length
        ):

            checksum = sum(received_data[:-1]) & 0xFF

            if checksum == received_data[-1]:

                if received_data[ack_header_index] == ack_header:

                    if received_data[ack_code_index] == 0x00:

                        # Distance value scaled by 4
                        target_range = (
                            received_data[ack_data_base_index] * 4
                        )

                        return 0, target_range

    return -1, 0


def kill():
    """Close serial connection safely."""
    global orcas_serial

    if orcas_serial and orcas_serial.is_open:
        orcas_serial.close()