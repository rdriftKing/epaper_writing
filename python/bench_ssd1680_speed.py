# *****************************************************************************
# * | File        : bench_ssd1680_speed.py
# * | Target      : Raspberry Pi Pico / Pico 2 W + Waveshare 2.9" CapTouch e-Paper
# * | Purpose     : Step 1 Hardware Benchmark (Datasheet Rev 0.14 Verification)
# * | Safety      : Strictly standard +/-15.0 V (VSH1=0x41, VSL=0x32, VGH=0x17)
# * |               + Panel's own Factory OTP VCOM (0x2D -> 0x2C)
# * |               + Automatic analog power-down in finally block
# * |
# * | Measures:
# * |   [0] Glass Temp (0x1B) & Factory OTP VCOM (0x2D) via bidirectional GP11
# * |   [1] FR = 0..7 true ms/frame, Hz, and fixed per-tick overhead
# * |   [2] SPI write speed (16 MHz vs 20 MHz) & Auto-Write RAM (0x46/0x47)
# * |   [3] Partial Gate Scan (0x01 MUX + 0x0F Gate Start + 0x45 Y-window)
# * |       at MUX = 296, 148, 64, 32, 16 (both FR=2 and fastest FR)
# * |   [4] EOPT (0x3F): 0x22 Normal vs 0x07 Keep Source Output (10 ticks)
# * |   [5] Booster Soft-Start (0x0C): D = 0x0F/0x0A/0x05/0x00 + 0x14/0x2F HV Ready
# * |   [6] XON (All Gate On) Full-Clear timing (XON=0 vs XON=1, +/-15V safe)
# * |   [7] Visual Partial-MUX test (left/right bars + middle MUX=32 black box)
# *****************************************************************************

from machine import Pin, SPI
import utime

# Hardware pins (Waveshare Pico-CapTouch-ePaper-2.9)
CLK_PIN  = 10
DIN_PIN  = 11
CS_PIN   = 9
DC_PIN   = 8
RST_PIN  = 12
BUSY_PIN = 13

EPD_PHYS_WIDTH  = 128
EPD_PHYS_HEIGHT = 296
ROW_BYTES       = EPD_PHYS_WIDTH // 8          # 16 bytes per physical gate row
FRAME_BYTES     = ROW_BYTES * EPD_PHYS_HEIGHT  # 4,736 bytes

# Safe datasheet nominal voltages (NO +/-16V overdrive)
SAFE_VGH  = 0x17  # 20.0 V
SAFE_VSH1 = 0x41  # +15.0 V
SAFE_VSH2 = 0xA8  # +5.0 V (POR)
SAFE_VSL  = 0x32  # -15.0 V
FALLBACK_VCOM = 0x38  # -1.40 V (measured factory OTP on this panel)

PARTIAL_OPT_37 = bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00])

_V_HOLD  = 0  # 00: VSS (0 V)
_V_BLACK = 1  # 01: VSH1 (+15 V)
_V_WHITE = 2  # 10: VSL  (-15 V)


def pack_phases(pa=0, pb=0, pc=0, pd=0):
    return ((pa & 3) << 6) | ((pb & 3) << 4) | ((pc & 3) << 2) | (pd & 3)


def build_lut(l0, l1, l2, l3, tp_a, tp_b=0, sr_ab=0, tp_c=0, tp_d=0, sr_cd=0,
              rp=0, fr=2, xon_ab=0, xon_cd=0, l4=0):
    """Build 153-byte SSD1680 LUT (cmd 0x32) per Datasheet Rev 0.14 Fig 6-6."""
    lut = bytearray(153)
    lut[0]  = l0 & 0xFF
    lut[12] = l1 & 0xFF
    lut[24] = l2 & 0xFF
    lut[36] = l3 & 0xFF
    lut[48] = l4 & 0xFF

    lut[60] = tp_a & 0xFF
    lut[61] = tp_b & 0xFF
    lut[62] = sr_ab & 0xFF
    lut[63] = tp_c & 0xFF
    lut[64] = tp_d & 0xFF
    lut[65] = sr_cd & 0xFF
    lut[66] = rp & 0xFF

    fr_nibble = fr & 0x07
    fr_byte = (fr_nibble << 4) | fr_nibble
    for i in range(144, 150):
        lut[i] = fr_byte

    # Byte 150: D7 = XON[0AB], D6 = XON[0CD]
    lut[150] = ((1 if xon_ab else 0) << 7) | ((1 if xon_cd else 0) << 6)
    return bytes(lut)


def decode_temp(b0, b1):
    raw12 = ((b0 << 8) | b1) >> 4
    if raw12 & 0x800:
        raw12 -= 0x1000
    return raw12 * 0.0625


def decode_vcom(reg_val):
    return -0.025 * reg_val


class SSD1680Bench:
    def __init__(self):
        self.rst  = Pin(RST_PIN, Pin.OUT, value=1)
        self.cs   = Pin(CS_PIN, Pin.OUT, value=1)
        self.dc   = Pin(DC_PIN, Pin.OUT, value=0)
        self.busy = Pin(BUSY_PIN, Pin.IN)

        self.spi = None
        self.clk = None
        self.mode = None
        self._one = bytearray(1)
        self.vcom_otp = FALLBACK_VCOM
        self._analog_is_on = False

        self.use_bitbang()

    # --- Bus mode switching (Bit-bang for reads <-> HW SPI up to 20 MHz for writes) ---
    def use_bitbang(self):
        if self.mode == "bb":
            return
        self.cs.value(1)
        if self.spi is not None:
            self.spi.deinit()
            self.spi = None
        self.clk = Pin(CLK_PIN, Pin.OUT, value=0)
        self.dc  = Pin(DC_PIN, Pin.OUT, value=0)
        self.mode = "bb"

    def use_hw_spi(self, baudrate=20_000_000):
        self.cs.value(1)
        if self.spi is not None:
            self.spi.deinit()
            self.spi = None
        self.clk = None
        self.spi = SPI(1, baudrate=baudrate, polarity=0, phase=0,
                       sck=Pin(CLK_PIN), mosi=Pin(DIN_PIN))
        # CRITICAL on Pico: GP8 is SPI1 default MISO; reclaim it as DC_PIN output!
        self.dc = Pin(DC_PIN, Pin.OUT, value=0)
        self.mode = "spi"

    # --- Low-level bit-bang helpers (proven in test_ssd1680_temp.py) ---
    def _bb_write_byte(self, sda_out, val):
        clk = self.clk
        for i in range(7, -1, -1):
            clk.value(0)
            sda_out.value((val >> i) & 1)
            utime.sleep_us(2)
            clk.value(1)
            utime.sleep_us(2)
        clk.value(0)

    def _bb_read_byte(self, sda_in):
        clk = self.clk
        val = 0
        for _ in range(8):
            clk.value(0)
            utime.sleep_us(2)
            clk.value(1)
            utime.sleep_us(2)
            val = (val << 1) | sda_in.value()
        clk.value(0)
        return val

    def read_reg(self, cmd, nbytes):
        """Half-duplex bidirectional read on GP11 (must be in bit-bang mode)."""
        if self.mode != "bb":
            self.use_bitbang()
        sda_out = Pin(DIN_PIN, Pin.OUT, value=0)
        self.cs.value(0)
        self.dc.value(0)
        self._bb_write_byte(sda_out, cmd)

        self.dc.value(1)
        sda_in = Pin(DIN_PIN, Pin.IN)
        utime.sleep_us(5)

        out = bytearray(nbytes)
        for idx in range(nbytes):
            out[idx] = self._bb_read_byte(sda_in)
        self.cs.value(1)
        return out

    # --- Unified command / data write ---
    def cmd(self, c, data=None):
        if self.mode == "bb":
            sda = Pin(DIN_PIN, Pin.OUT, value=0)
            self.cs.value(0)
            self.dc.value(0)
            self._bb_write_byte(sda, c)
            if data:
                self.dc.value(1)
                for b in data:
                    self._bb_write_byte(sda, b)
            self.cs.value(1)
        else:
            self._one[0] = c & 0xFF
            self.dc.value(0)
            self.cs.value(0)
            self.spi.write(self._one)
            self.cs.value(1)
            if data is not None:
                self.dc.value(1)
                self.cs.value(0)
                if isinstance(data, (bytes, bytearray, memoryview)):
                    self.spi.write(data)
                else:
                    self.spi.write(bytes(data))
                self.cs.value(1)

    def wait_busy_us(self, timeout_ms=3000, tag=""):
        """High-resolution BUSY wait returning elapsed microseconds (or -1 on timeout)."""
        t0 = utime.ticks_us()
        limit_us = timeout_ms * 1000
        busy = self.busy
        while busy.value() == 1:
            if utime.ticks_diff(utime.ticks_us(), t0) > limit_us:
                print("  WARNING: BUSY timeout (> {} ms) at [{}]! Recovering via HW reset...".format(
                    timeout_ms, tag or "busy"
                ))
                self.rst.value(0)
                utime.sleep_ms(2)
                self.rst.value(1)
                utime.sleep_ms(10)
                self._analog_is_on = False
                return -1
        return utime.ticks_diff(utime.ticks_us(), t0)

    def hw_reset(self):
        self.rst.value(1)
        utime.sleep_ms(20)
        self.rst.value(0)
        utime.sleep_ms(2)
        self.rst.value(1)
        utime.sleep_ms(20)
        self._analog_is_on = False
        self.wait_busy_us(tag="hw_reset")

    def init_display(self):
        self.hw_reset()
        self.cmd(0x12)  # SWRESET
        self.wait_busy_us()

        self.set_mux_and_start(296, 0)
        self.cmd(0x11, (0x03,))         # X inc, Y inc
        self.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
        self.cmd(0x21, (0x00, 0x80))    # Normal RAM, Source S8..S167
        self.cmd(0x3C, (0x80,))         # Border = VCOM
        self.set_cursor(0, 0)
        self.wait_busy_us()

    def set_mux_and_start(self, mux_lines, gate_start):
        m = mux_lines - 1
        self.cmd(0x01, (m & 0xFF, (m >> 8) & 0x01, 0x00))
        self.cmd(0x0F, (gate_start & 0xFF, (gate_start >> 8) & 0x01))

    def set_window(self, x_start, y_start, x_end, y_end):
        self.cmd(0x44, ((x_start >> 3) & 0xFF, (x_end >> 3) & 0xFF))
        self.cmd(0x45, (y_start & 0xFF, (y_start >> 8) & 0xFF,
                        y_end & 0xFF, (y_end >> 8) & 0xFF))

    def set_cursor(self, x, y):
        self.cmd(0x4E, ((x >> 3) & 0xFF,))
        self.cmd(0x4F, (y & 0xFF, (y >> 8) & 0xFF))

    def load_lut(self, lut, eopt=0x22):
        self.cmd(0x32, lut)
        self.wait_busy_us()
        self.cmd(0x3F, (eopt,))
        self.cmd(0x03, (SAFE_VGH,))
        self.cmd(0x04, (SAFE_VSH1, SAFE_VSH2, SAFE_VSL))
        self.cmd(0x2C, (self.vcom_otp,))

    def analog_on(self):
        self.cmd(0x22, (0xC0,))
        self.cmd(0x20)
        dt = self.wait_busy_us(tag="analog_on")
        if dt >= 0:
            self._analog_is_on = True
        return dt

    def analog_off(self):
        # CRITICAL: Never send 0x22 0x03 + 0x20 when Clock/Analog is already OFF,
        # otherwise SSD1680 latches BUSY=1 with no internal clock and deadlocks!
        if not self._analog_is_on:
            return 0
        self.wait_busy_us(tag="analog_off_pre")
        self.cmd(0x22, (0x03,))
        self.cmd(0x20)
        dt = self.wait_busy_us(tag="analog_off")
        self._analog_is_on = False
        return dt

    def trigger_tick_us(self):
        """Trigger one Mode 2 display tick (0x22 0x0C) with Analog/Clock already ON."""
        self.cmd(0x22, (0x0C,))
        self.cmd(0x20)
        return self.wait_busy_us(tag="tick")

    def auto_fill_white_us(self):
        """Hardware Auto-Write RAM (0x46 & 0x47) all-white (A=0xE5: val=1, H=296, W=176)."""
        t0 = utime.ticks_us()
        self.cmd(0x46, (0xE5,))
        self.wait_busy_us()
        self.cmd(0x47, (0xE5,))
        self.wait_busy_us()
        return utime.ticks_diff(utime.ticks_us(), t0)


def measure_tick_ms(epd, lut, reps=3, warmup=1, eopt=0x22):
    epd.load_lut(lut, eopt=eopt)
    for _ in range(warmup):
        epd.trigger_tick_us()
    total_us = 0
    for _ in range(reps):
        dt = epd.trigger_tick_us()
        if dt < 0:
            return -1.0
        total_us += dt
    return (total_us / reps) / 1000.0


def main():
    print("=" * 68)
    print("  SSD1680 Step 1 Speed & Feature Benchmark (Safe +/-15.0 V)")
    print("=" * 68)

    epd = SSD1680Bench()
    try:
        # ---------------------------------------------------------------------
        # [0] Probe Glass Temp & Factory OTP VCOM (Bit-Bang on GP11)
        # ---------------------------------------------------------------------
        print("\n[Test 0] Bidirectional SPI Probe (Temp + Factory OTP VCOM)")
        epd.hw_reset()
        epd.cmd(0x12)
        epd.wait_busy_us()
        epd.cmd(0x18, (0x80,))
        epd.cmd(0x22, (0xB0,))  # Enable Clock + Load Temp + Load LUT (no display)
        epd.cmd(0x20)
        epd.wait_busy_us()

        st_reg   = epd.read_reg(0x2F, 1)[0]
        raw_temp = epd.read_reg(0x1B, 2)
        otp_opt  = epd.read_reg(0x2D, 11)

        epd.cmd(0x22, (0x01,))  # Disable Clock
        epd.cmd(0x20)
        epd.wait_busy_us()

        glass_temp = decode_temp(raw_temp[0], raw_temp[1])
        vcom_raw = otp_opt[1]
        if 0x08 <= vcom_raw <= 0x78 and (vcom_raw & 0x03) == 0:
            epd.vcom_otp = vcom_raw
        else:
            epd.vcom_otp = FALLBACK_VCOM

        print("  Status (0x2F)     : 0x{:02X}".format(st_reg))
        print("  Glass Temp (0x1B) : {:.2f} C".format(glass_temp))
        print("  OTP VCOM (0x2D[1]): 0x{:02X} ({:.2f} V) -> using 0x{:02X}".format(
            vcom_raw, decode_vcom(vcom_raw), epd.vcom_otp
        ))

        # Switch to HW SPI 20 MHz and initialize clean white canvas
        epd.use_hw_spi(20_000_000)
        epd.init_display()
        white_frame = bytearray(FRAME_BYTES)
        for i in range(FRAME_BYTES):
            white_frame[i] = 0xFF

        epd.set_cursor(0, 0)
        epd.cmd(0x24, white_frame)
        epd.set_cursor(0, 0)
        epd.cmd(0x26, white_frame)
        epd.cmd(0x22, (0xF7,))  # Clean OTP baseline clear
        epd.cmd(0x20)
        otp_clear_ms = epd.wait_busy_us() / 1000.0
        print("  Baseline OTP Full Clear (0x22 0xF7): {:.1f} ms".format(otp_clear_ms))

        # ---------------------------------------------------------------------
        # [1] FR = 0..7 Frame Rate Sweep (25 Hz .. 200 Hz)
        # ---------------------------------------------------------------------
        print("\n[Test 1] FR = 0..7 Frame Rate Sweep (296 MUX, Analog ON)")
        print("  FR |  1f (ms) |  5f (ms) | ms/frame |  Est Hz | Fixed Ovh (ms)")
        print("  ---+----------+----------+----------+---------+---------------")

        epd.cmd(0x37, PARTIAL_OPT_37)
        # Keep RAMs all white (L3=0V hold) so panel is zero-stressed during timing
        epd.load_lut(build_lut(
            pack_phases(_V_HOLD), pack_phases(_V_WHITE),
            pack_phases(_V_BLACK), pack_phases(_V_HOLD),
            tp_a=1, fr=2
        ))
        epd.analog_on()

        fr_results = []
        best_fr = 2
        best_1f_ms = 99999.0
        best_ms_per_f = 24.0

        for fr in range(8):
            lut_1f = build_lut(
                pack_phases(_V_HOLD), pack_phases(_V_WHITE),
                pack_phases(_V_BLACK), pack_phases(_V_HOLD),
                tp_a=1, fr=fr
            )
            lut_5f = build_lut(
                pack_phases(_V_HOLD), pack_phases(_V_WHITE),
                pack_phases(_V_BLACK), pack_phases(_V_HOLD),
                tp_a=5, fr=fr
            )
            t1 = measure_tick_ms(epd, lut_1f, reps=3, warmup=1)
            t5 = measure_tick_ms(epd, lut_5f, reps=2, warmup=1)
            ms_f = (t5 - t1) / 4.0 if (t5 > t1 and t1 > 0) else 0.0
            hz = (1000.0 / ms_f) if ms_f > 0.1 else 0.0
            ovh = (t1 - ms_f) if ms_f > 0.1 else t1
            fr_results.append((fr, t1, t5, ms_f, hz, ovh))
            print("  {:2d} | {:8.2f} | {:8.2f} | {:8.2f} | {:7.1f} | {:14.2f}".format(
                fr, t1, t5, ms_f, hz, ovh
            ))
            if ms_f > 1.0 and t1 < best_1f_ms:
                best_1f_ms = t1
                best_fr = fr
                best_ms_per_f = ms_f

        print("  --> Fastest valid FR = {} ({:.2f} ms/frame, ~{:.1f} Hz, 1f BUSY = {:.2f} ms)".format(
            best_fr, best_ms_per_f, 1000.0 / best_ms_per_f, best_1f_ms
        ))

        # ---------------------------------------------------------------------
        # [2] SPI 16 MHz vs 20 MHz & Hardware Auto-Write RAM (0x46 / 0x47)
        # ---------------------------------------------------------------------
        print("\n[Test 2] SPI Bulk Dual-RAM Write (16 vs 20 MHz) & Auto-Write RAM (0x46/0x47)")
        for baud in (16_000_000, 20_000_000):
            epd.use_hw_spi(baud)
            t0 = utime.ticks_us()
            for _ in range(5):
                epd.set_cursor(0, 0)
                epd.cmd(0x26, white_frame)
                epd.set_cursor(0, 0)
                epd.cmd(0x24, white_frame)
            avg_ms = utime.ticks_diff(utime.ticks_us(), t0) / 5000.0
            print("  SPI {:2d} MHz (actual: {}) -> Dual-RAM 9472B = {:.2f} ms".format(
                baud // 1_000_000, epd.spi, avg_ms
            ))

        auto_ms = epd.auto_fill_white_us() / 1000.0
        print("  HW Auto-Write White Both RAMs (0x46+0x47 0xE5) = {:.2f} ms".format(auto_ms))

        # ---------------------------------------------------------------------
        # [3] Partial Gate Scan (0x01 MUX + 0x0F Gate Start + 0x45 Y-window)
        # ---------------------------------------------------------------------
        print("\n[Test 3] Partial Gate Scan (0x01 MUX + 0x0F Gate Start + 0x45 Window)")
        test_frs = [2] if best_fr == 2 else [2, best_fr]
        for fr in test_frs:
            print("  --- FR = {} ---".format(fr))
            print("  MUX | Start | SPI 2xRAM(ms) |  1f (ms) |  5f (ms) | ms/frame | Est 1-tick(ms)")
            print("  ----+-------+---------------+----------+----------+----------+---------------")
            lut_1f = build_lut(
                pack_phases(_V_HOLD), pack_phases(_V_WHITE),
                pack_phases(_V_BLACK), pack_phases(_V_HOLD),
                tp_a=1, fr=fr
            )
            lut_5f = build_lut(
                pack_phases(_V_HOLD), pack_phases(_V_WHITE),
                pack_phases(_V_BLACK), pack_phases(_V_HOLD),
                tp_a=5, fr=fr
            )
            for mux in (296, 148, 64, 32, 16):
                start = 0 if mux == 296 else 112
                epd.set_mux_and_start(mux, start)
                epd.set_window(0, start, EPD_PHYS_WIDTH - 1, start + mux - 1)
                sub_mv = memoryview(white_frame)[:mux * ROW_BYTES]

                t0 = utime.ticks_us()
                for _ in range(3):
                    epd.set_cursor(0, start)
                    epd.cmd(0x26, sub_mv)
                    epd.set_cursor(0, start)
                    epd.cmd(0x24, sub_mv)
                spi_ms = utime.ticks_diff(utime.ticks_us(), t0) / 3000.0

                t1 = measure_tick_ms(epd, lut_1f, reps=3, warmup=1)
                t5 = measure_tick_ms(epd, lut_5f, reps=2, warmup=1)
                ms_f = (t5 - t1) / 4.0 if (t5 > t1 and t1 > 0) else 0.0
                print("  {:3d} | {:5d} | {:13.2f} | {:8.2f} | {:8.2f} | {:8.2f} | {:14.2f}".format(
                    mux, start, spi_ms, t1, t5, ms_f, spi_ms + t1
                ))

        # Restore full 296 MUX window
        epd.set_mux_and_start(296, 0)
        epd.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)

        # ---------------------------------------------------------------------
        # [4] EOPT (0x3F): 0x22 Normal vs 0x07 Keep Previous Source Output
        # ---------------------------------------------------------------------
        print("\n[Test 4] EOPT (0x3F) Comparison at FR={} (10 consecutive 1-frame ticks)".format(best_fr))
        lut_fast_1f = build_lut(
            pack_phases(_V_HOLD), pack_phases(_V_WHITE),
            pack_phases(_V_BLACK), pack_phases(_V_HOLD),
            tp_a=1, fr=best_fr
        )
        for label, eopt_val in (("0x22 Normal", 0x22), ("0x07 Keep  ", 0x07)):
            epd.load_lut(lut_fast_1f, eopt=eopt_val)
            epd.trigger_tick_us()  # warm-up
            t0 = utime.ticks_us()
            for _ in range(10):
                epd.trigger_tick_us()
            tot_ms = utime.ticks_diff(utime.ticks_us(), t0) / 1000.0
            print("  EOPT {} -> 10 ticks = {:6.2f} ms ({:.2f} ms/tick)".format(
                label, tot_ms, tot_ms / 10.0
            ))

        # Restore normal EOPT and power down analog cleanly before Test 5
        epd.cmd(0x3F, (0x22,))
        epd.analog_off()

        # ---------------------------------------------------------------------
        # [5] Booster Soft-Start (0x0C) + HV Ready Detection (0x14 / 0x2F)
        # ---------------------------------------------------------------------
        print("\n[Test 5] Booster Soft-Start (0x0C) Wake Time & HV Ready (0x14 -> 0x2F)")
        print("  Setting         | Wake(ms) | 0x14(ms) | Status(0x2F) | HV_Ready | VCI_OK")
        print("  ----------------+----------+----------+--------------+----------+-------")
        epd.use_bitbang()
        for label, d_byte in (
            ("90ms (POR 0x0F)", 0x0F),
            ("70ms (0x0A)    ", 0x0A),
            ("50ms (0x05)    ", 0x05),
            ("30ms (0x00)    ", 0x00),
        ):
            epd.analog_off()
            utime.sleep_ms(120)  # Let booster capacitors bleed/settle

            epd.cmd(0x0C, (0x8B, 0x9C, 0x96, d_byte))
            wake_us = epd.analog_on()
            wake_ms = wake_us / 1000.0 if wake_us >= 0 else -1.0

            # 1-shot HV Ready Detection (0x14 0x00) + VCI Detection (0x15 0x04)
            epd.cmd(0x14, (0x00,))
            hv_us = epd.wait_busy_us(tag="0x14_hv")
            hv_ms = hv_us / 1000.0 if hv_us >= 0 else -1.0

            if hv_us >= 0:
                epd.cmd(0x15, (0x04,))
                epd.wait_busy_us(tag="0x15_vci")

            st = epd.read_reg(0x2F, 1)[0]
            hv_ready = ((st & 0x20) == 0)
            vci_ok   = ((st & 0x10) == 0)
            print("  {} | {:8.2f} | {:8.2f} |     0x{:02X}     |   {:4s}   |  {:4s}".format(
                label, wake_ms, hv_ms, st, "PASS" if hv_ready else "FAIL", "PASS" if vci_ok else "FAIL"
            ))
            epd.analog_off()

        # Re-init cleanly in HW SPI 20 MHz before Test 6 & Test 7 (ensures fresh state)
        epd.use_hw_spi(20_000_000)
        epd.init_display()

        # ---------------------------------------------------------------------
        # [6] XON (All Gate On) Full-Clear Timing (Safe +/-15V, L4=0)
        # ---------------------------------------------------------------------
        print("\n[Test 6] XON (All Gate On) Full-Clear Timing (+/-15V, 10B->10W + 8W Settle)")
        epd.set_cursor(0, 0)
        epd.cmd(0x24, white_frame)
        epd.set_cursor(0, 0)
        epd.cmd(0x26, white_frame)
        for label, xon_flag in (("XON=0 (Normal Scan)", 0), ("XON=1 (All Gate On)", 1)):
            lut_clr = build_lut(
                pack_phases(_V_BLACK, _V_WHITE, _V_BLACK),
                pack_phases(_V_BLACK, _V_WHITE, _V_WHITE),
                pack_phases(_V_BLACK, _V_WHITE, _V_BLACK),
                pack_phases(_V_BLACK, _V_WHITE, _V_WHITE),
                tp_a=10, tp_b=10, sr_ab=0, tp_c=8,
                fr=2, xon_ab=xon_flag, xon_cd=0
            )
            epd.load_lut(lut_clr, eopt=0x22)
            epd.cmd(0x22, (0xC7,))  # Mode 1 Full Refresh (Clock+Analog ON -> Disp -> OFF)
            epd.cmd(0x20)
            clr_ms = epd.wait_busy_us() / 1000.0
            print("  {} -> {:.1f} ms".format(label, clr_ms))

        # ---------------------------------------------------------------------
        # [7] Visual Verification: Partial Gate Scan (MUX=32, Start=112)
        # ---------------------------------------------------------------------
        print("\n[Test 7] Visual Verification of Partial Gate Scan (MUX=32, Start=112)")
        # 1) Paint full-screen white + 2 thin reference bars at landscape X=20..24 and X=270..274
        ref_buf = bytearray(FRAME_BYTES)
        for i in range(FRAME_BYTES):
            ref_buf[i] = 0xFF
        for y_phys in range(20, 25):          # Left anchor bar (landscape X=20..24)
            base = y_phys * ROW_BYTES
            for b in range(2, 14):
                ref_buf[base + b] = 0x00
        for y_phys in range(270, 275):        # Right anchor bar (landscape X=270..274)
            base = y_phys * ROW_BYTES
            for b in range(2, 14):
                ref_buf[base + b] = 0x00

        epd.set_mux_and_start(296, 0)
        epd.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
        epd.set_cursor(0, 0)
        epd.cmd(0x24, ref_buf)
        epd.set_cursor(0, 0)
        epd.cmd(0x26, ref_buf)
        epd.cmd(0x22, (0xF7,))
        epd.cmd(0x20)
        epd.wait_busy_us()

        # 2) Now restrict Gate scan ONLY to MUX=32, Start=112 (landscape X=112..143)
        #    and draw a black square at landscape X=116..139, Y=40..87 using best_fr!
        mux = 32
        start = 112
        old_win = bytearray(mux * ROW_BYTES)
        new_win = bytearray(mux * ROW_BYTES)
        for i in range(len(old_win)):
            old_win[i] = 0xFF
            new_win[i] = 0xFF
        # Landscape Y=40..87 -> physical X=40..87 -> bytes 5..10
        for rel_y in range(4, 28):            # X_land = 116..139
            base = rel_y * ROW_BYTES
            for b in range(5, 11):
                new_win[base + b] = 0x00      # Old=1, New=0 -> L2 (Black)

        epd.cmd(0x37, PARTIAL_OPT_37)
        epd.set_mux_and_start(mux, start)
        epd.set_window(0, start, EPD_PHYS_WIDTH - 1, start + mux - 1)

        lut_vis = build_lut(
            pack_phases(_V_HOLD), pack_phases(_V_WHITE),
            pack_phases(_V_BLACK), pack_phases(_V_HOLD),
            tp_a=1, fr=best_fr
        )
        epd.load_lut(lut_vis, eopt=0x22)
        epd.analog_on()

        # Deliver ~160 ms total black pulse at best_fr
        n_ticks = max(6, min(28, int(160.0 / best_ms_per_f + 0.5)))
        t0 = utime.ticks_us()
        for _ in range(n_ticks):
            epd.set_cursor(0, start)
            epd.cmd(0x26, old_win)
            epd.set_cursor(0, start)
            epd.cmd(0x24, new_win)
            epd.trigger_tick_us()
        draw_ms = utime.ticks_diff(utime.ticks_us(), t0) / 1000.0

        print("  Partial MUX=32 draw ({} ticks @ FR={}): {:.1f} ms ({:.2f} ms/tick)".format(
            n_ticks, best_fr, draw_ms, draw_ms / n_ticks
        ))
        print("\n" + "=" * 68)
        print("  VISUAL CHECK ON SCREEN:")
        print("  1. Left & Right thin vertical bars should be intact & crisp.")
        print("  2. A solid BLACK square should appear in the center (X=116..139).")
        print("  3. Areas outside the center strip should stay PURE WHITE")
        print("     (no black bands, no corruption, no gray fog).")
        print("=" * 68)

    finally:
        # Always restore full MUX & power down analog cleanly to protect glass!
        try:
            epd.analog_off()
            epd.set_mux_and_start(296, 0)
            epd.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
            print("\n[Cleanup] Analog OFF (0x22 0x03) & full MUX restored. Done!")
        except Exception as e:
            print("Cleanup warning:", e)


if __name__ == "__main__":
    main()
