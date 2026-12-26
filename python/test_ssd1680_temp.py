# *****************************************************************************
# * | File   : test_ssd1680_temp.py
# * | Target : Raspberry Pi Pico / Pico 2 W + Waveshare 2.9" CapTouch e-Paper
# * | Goal   : Test reading SSD1680 internal temperature (cmd 0x1B) via
# * |          bidirectional half-duplex SPI on GP11 (DIN) with ZERO rewiring!
# *****************************************************************************

from machine import Pin, ADC
import utime

# Waveshare Pico-CapTouch-ePaper-2.9 pins
CLK_PIN  = 10
DIN_PIN  = 11   # Bidirectional SDA (MOSI during cmd write, INPUT during read)
CS_PIN   = 9
DC_PIN   = 8
RST_PIN  = 12
BUSY_PIN = 13

clk  = Pin(CLK_PIN, Pin.OUT, value=0)
cs   = Pin(CS_PIN, Pin.OUT, value=1)
dc   = Pin(DC_PIN, Pin.OUT, value=0)
rst  = Pin(RST_PIN, Pin.OUT, value=1)
busy = Pin(BUSY_PIN, Pin.IN)


def wait_busy(timeout_ms=2000):
    t0 = utime.ticks_ms()
    while busy.value() == 1:
        if utime.ticks_diff(utime.ticks_ms(), t0) > timeout_ms:
            print("WARNING: BUSY timeout!")
            return False
        utime.sleep_ms(2)
    return True


def hw_reset():
    rst.value(1)
    utime.sleep_ms(20)
    rst.value(0)
    utime.sleep_ms(2)
    rst.value(1)
    utime.sleep_ms(20)
    wait_busy()


def bb_write_byte(sda_out, val):
    """Bit-bang 1 byte MSB-first (SPI Mode 0: latch on CLK rising edge)."""
    for i in range(7, -1, -1):
        clk.value(0)
        sda_out.value((val >> i) & 1)
        utime.sleep_us(2)
        clk.value(1)
        utime.sleep_us(2)
    clk.value(0)


def bb_read_byte(sda_in):
    """Bit-bang read 1 byte MSB-first (SSD1680 outputs on falling, sample on high)."""
    val = 0
    for _ in range(8):
        clk.value(0)
        utime.sleep_us(2)
        clk.value(1)
        utime.sleep_us(2)
        val = (val << 1) | sda_in.value()
    clk.value(0)
    return val


def send_cmd(cmd, data=()):
    sda = Pin(DIN_PIN, Pin.OUT, value=0)
    cs.value(0)
    dc.value(0)
    bb_write_byte(sda, cmd)
    if data:
        dc.value(1)
        for b in data:
            bb_write_byte(sda, b)
    cs.value(1)


def read_reg(cmd, nbytes):
    """Send 1-byte command with DC=0, then switch GP11 to INPUT and read nbytes with DC=1."""
    sda = Pin(DIN_PIN, Pin.OUT, value=0)
    cs.value(0)
    dc.value(0)
    bb_write_byte(sda, cmd)

    # Release DIN (GP11) so SSD1680 can drive it without bus contention!
    dc.value(1)
    sda_in = Pin(DIN_PIN, Pin.IN)
    utime.sleep_us(5)

    out = bytearray(nbytes)
    for idx in range(nbytes):
        out[idx] = bb_read_byte(sda_in)

    cs.value(1)
    return out


def decode_ssd1680_temp(b0, b1):
    """Decode 12-bit two's complement temperature (0.0625 C / LSB)."""
    raw12 = ((b0 << 8) | b1) >> 4
    if raw12 & 0x800:      # Negative temperature (sign bit D11 == 1)
        raw12 -= 0x1000
    return raw12 * 0.0625


def decode_vcom(reg_val):
    """SSD1680 0x2C VCOM register: -0.025 V per LSB (0x00=0.0V .. 0x78=-3.0V)."""
    return -0.025 * reg_val


def format_ascii(buf):
    return "".join(chr(b) if 32 <= b <= 126 else "." for b in buf)


def read_pico_internal_temp():
    """Cross-check with Pico / Pico 2 W onboard RP2040/RP2350 ADC(4) sensor."""
    adc = ADC(4)
    v = adc.read_u16() * (3.3 / 65535.0)
    return 27.0 - (v - 0.706) / 0.001721


def main():
    print("=== SSD1680 Bidirectional SPI Probe (Temp + OTP VCOM + User ID) ===")
    hw_reset()

    # Software reset
    send_cmd(0x12)
    wait_busy()

    # 1. Select internal temperature sensor (0x18 = 0x80)
    send_cmd(0x18, (0x80,))

    # 2. Enable clock + load temperature + load OTP LUT (keep clock ON for reads; no display!)
    #    0xB0 = Enable Clock (0x80) + Load Temp (0x20) + Load LUT (0x10)
    send_cmd(0x22, (0xB0,))
    send_cmd(0x20)
    wait_busy()

    # 3. Read Status (0x2F), Temperature (0x1B), OTP Display Option (0x2D), User ID (0x2E)
    status   = read_reg(0x2F, 1)
    raw_temp = read_reg(0x1B, 2)
    otp_opt  = read_reg(0x2D, 11)
    user_id  = read_reg(0x2E, 10)

    # Turn off clock cleanly after reads
    send_cmd(0x22, (0x01,))
    send_cmd(0x20)
    wait_busy()

    epd_temp  = decode_ssd1680_temp(raw_temp[0], raw_temp[1])
    pico_temp = read_pico_internal_temp()

    print("\n--- [1] Chip Status & Temperature ---")
    print("Status (0x2F)          :", [hex(b) for b in status])
    print("Temp Raw (0x1B)        :", [hex(b) for b in raw_temp])
    print("SSD1680 Glass Temp     : {:.2f} C".format(epd_temp))
    print("Pico Chip Temp (ADC4)  : {:.2f} C  (reference only)".format(pico_temp))

    print("\n--- [2] Factory OTP Display Option (0x2D, 11 bytes) ---")
    print("Raw 11 bytes           :", ["0x{:02X}".format(b) for b in otp_opt])
    vcom_sel = otp_opt[0]
    vcom_val = otp_opt[1]
    disp_mode = otp_opt[2:7]
    wf_ver    = otp_opt[7:11]
    print("  Byte 0   VCOM OTP Sel: 0x{:02X} (0x37 Byte A)".format(vcom_sel))
    print("  Byte 1   Factory VCOM: 0x{:02X} ({:.3f} V, corresponds to cmd 0x2C)".format(
        vcom_val, decode_vcom(vcom_val)
    ))
    print("  Byte 2-6 Display Mode: {} (0x37 Bytes B..F, PingPong bit={})".format(
        ["0x{:02X}".format(b) for b in disp_mode],
        1 if (disp_mode[4] & 0x40) else 0,
    ))
    print("  Byte 7-10 WF Version : {} (ASCII: '{}')".format(
        ["0x{:02X}".format(b) for b in wf_ver], format_ascii(wf_ver)
    ))

    print("\n--- [3] Factory OTP User ID (0x2E, 10 bytes) ---")
    print("Raw 10 bytes           :", ["0x{:02X}".format(b) for b in user_id])
    print("ASCII                  : '{}'".format(format_ascii(user_id)))

    # Loop 5 times so you can touch the screen with your finger to verify live temp rise
    print("\n--- [4] Live Temp (touch screen gently to watch temp change) ---")
    for n in range(1, 6):
        utime.sleep_ms(1500)
        send_cmd(0x22, (0xB1,))
        send_cmd(0x20)
        wait_busy()
        raw_temp = read_reg(0x1B, 2)
        epd_temp = decode_ssd1680_temp(raw_temp[0], raw_temp[1])
        print("[#{}/5] Raw={} -> {:.2f} C".format(n, [hex(b) for b in raw_temp], epd_temp))


if __name__ == "__main__":
    main()
