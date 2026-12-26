# *****************************************************************************
# * | File        : bench_eopt07_visual.py
# * | Target      : Raspberry Pi Pico / Pico 2 W + Waveshare 2.9" CapTouch e-Paper
# * | Purpose     : 5-Second Visual A/B/C Check for EOPT=0x07 + Partial MUX + L3=White
# * |               Compares FR=4 (100Hz) vs FR=6 (150Hz) vs FR=7 (175Hz) side-by-side
# * |               with identical ~180 ms black drive dose (+/-15.0 V safe, OTP VCOM).
# *****************************************************************************

from machine import Pin, SPI
import framebuf
import utime

CLK_PIN  = 10
DIN_PIN  = 11
CS_PIN   = 9
DC_PIN   = 8
RST_PIN  = 12
BUSY_PIN = 13

LAND_W          = 296
LAND_H          = 128
EPD_PHYS_WIDTH  = 128
EPD_PHYS_HEIGHT = 296
ROW_BYTES       = EPD_PHYS_WIDTH // 8          # 16
FRAME_BYTES     = ROW_BYTES * EPD_PHYS_HEIGHT  # 4,736

SAFE_VGH      = 0x17  # 20.0 V
SAFE_VSH1     = 0x41  # +15.0 V
SAFE_VSH2     = 0xA8  # +5.0 V
SAFE_VSL      = 0x32  # -15.0 V
FALLBACK_VCOM = 0x38  # -1.40 V

PARTIAL_OPT_37 = bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00])

_V_HOLD  = 0
_V_BLACK = 1
_V_WHITE = 2


def pack_phases(pa=0, pb=0, pc=0, pd=0):
    return ((pa & 3) << 6) | ((pb & 3) << 4) | ((pc & 3) << 2) | (pd & 3)


def build_lut(l0, l1, l2, l3, tp_a, fr=4):
    lut = bytearray(153)
    lut[0]  = l0 & 0xFF
    lut[12] = l1 & 0xFF
    lut[24] = l2 & 0xFF
    lut[36] = l3 & 0xFF
    lut[60] = tp_a & 0xFF
    fr_n = fr & 0x07
    fr_b = (fr_n << 4) | fr_n
    for i in range(144, 150):
        lut[i] = fr_b
    return bytes(lut)


def transpose_land_to_phys(src, dst):
    """Exact same ROTATE_90 transpose as Pico_ePaper_Handwriting.py (MONO_VLSB -> MONO_HLSB)."""
    for page in range(16):
        src_base = page * 296
        dst_idx = 15 - page
        for x in range(296):
            dst[dst_idx] = src[src_base + x]
            dst_idx += 16


class EPDVisualTest:
    def __init__(self):
        self.rst  = Pin(RST_PIN, Pin.OUT, value=1)
        self.cs   = Pin(CS_PIN, Pin.OUT, value=1)
        self.dc   = Pin(DC_PIN, Pin.OUT, value=0)
        self.busy = Pin(BUSY_PIN, Pin.IN)
        self.spi  = None
        self.clk  = None
        self.mode = None
        self._one = bytearray(1)
        self._analog_is_on = False
        self.vcom_otp = FALLBACK_VCOM

    def use_bitbang(self):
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
        self.dc = Pin(DC_PIN, Pin.OUT, value=0)
        self.mode = "spi"

    def _bb_write_byte(self, sda, val):
        clk = self.clk
        for i in range(7, -1, -1):
            clk.value(0)
            sda.value((val >> i) & 1)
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

    def read_reg(self, c, nbytes):
        if self.mode != "bb":
            self.use_bitbang()
        sda = Pin(DIN_PIN, Pin.OUT, value=0)
        self.cs.value(0)
        self.dc.value(0)
        self._bb_write_byte(sda, c)
        self.dc.value(1)
        sda_in = Pin(DIN_PIN, Pin.IN)
        utime.sleep_us(5)
        out = bytearray(nbytes)
        for i in range(nbytes):
            out[i] = self._bb_read_byte(sda_in)
        self.cs.value(1)
        return out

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

    def wait_busy_us(self, timeout_ms=8000, tag=""):
        t0 = utime.ticks_us()
        limit_us = timeout_ms * 1000
        busy = self.busy
        while busy.value() == 1:
            if utime.ticks_diff(utime.ticks_us(), t0) > limit_us:
                print("  WARNING: BUSY timeout (> {} ms) at [{}]".format(timeout_ms, tag))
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

    def probe_otp_vcom(self):
        self.use_bitbang()
        self.hw_reset()
        self.cmd(0x12)
        self.wait_busy_us(tag="swreset")
        self.cmd(0x18, (0x80,))
        self.cmd(0x22, (0xB0,))
        self.cmd(0x20)
        self.wait_busy_us(tag="load_otp")
        otp = self.read_reg(0x2D, 11)
        raw_t = self.read_reg(0x1B, 2)
        self.cmd(0x22, (0x01,))
        self.cmd(0x20)
        self.wait_busy_us(tag="clk_off")

        v = otp[1]
        if 0x08 <= v <= 0x78 and (v & 0x03) == 0:
            self.vcom_otp = v
        raw12 = ((raw_t[0] << 8) | raw_t[1]) >> 4
        if raw12 & 0x800:
            raw12 -= 0x1000
        return raw12 * 0.0625, self.vcom_otp

    def init_display(self):
        self.use_hw_spi(20_000_000)
        self.hw_reset()
        self.cmd(0x12)
        self.wait_busy_us(tag="swreset")
        self.set_mux_and_start(296, 0)
        self.cmd(0x11, (0x03,))
        self.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
        self.cmd(0x21, (0x00, 0x80))
        self.cmd(0x3C, (0x80,))
        self.set_cursor(0, 0)
        self.wait_busy_us(tag="init")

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

    def load_lut(self, lut, eopt=0x07):
        self.cmd(0x32, lut)
        self.wait_busy_us(tag="lut")
        self.cmd(0x3F, (eopt,))
        self.cmd(0x03, (SAFE_VGH,))
        self.cmd(0x04, (SAFE_VSH1, SAFE_VSH2, SAFE_VSL))
        self.cmd(0x2C, (self.vcom_otp,))

    def analog_on(self):
        if self._analog_is_on:
            return 0
        # Verified 30 ms fast booster soft-start (Test 5 PASS)
        self.cmd(0x0C, (0x8B, 0x9C, 0x96, 0x00))
        self.cmd(0x22, (0xC0,))
        self.cmd(0x20)
        dt = self.wait_busy_us(tag="analog_on")
        if dt >= 0:
            self._analog_is_on = True
        return dt

    def analog_off(self):
        if not self._analog_is_on:
            return 0
        self.cmd(0x22, (0x03,))
        self.cmd(0x20)
        dt = self.wait_busy_us(tag="analog_off")
        self._analog_is_on = False
        return dt

    def tick_us(self):
        self.cmd(0x22, (0x0C,))
        self.cmd(0x20)
        return self.wait_busy_us(tag="tick")


def main():
    print("=" * 66)
    print("  Option A: Visual A/B/C Test (EOPT=0x07 + Partial MUX + L3=White)")
    print("=" * 66)

    epd = EPDVisualTest()
    try:
        temp_c, vcom = epd.probe_otp_vcom()
        print("Glass Temp: {:.2f} C | Factory OTP VCOM: 0x{:02X} ({:.2f} V)".format(
            temp_c, vcom, -0.025 * vcom
        ))

        epd.init_display()

        # 1) Paint spotless white canvas + top labels + thin border guide using OTP Full Refresh
        land_buf = bytearray(LAND_W * LAND_H // 8)
        fb = framebuf.FrameBuffer(land_buf, LAND_W, LAND_H, framebuf.MONO_VLSB)
        fb.fill(1)  # White
        fb.text("FR4:100Hz", 12, 4, 0)
        fb.text("FR6:150Hz", 112, 4, 0)
        fb.text("FR7:175Hz", 212, 4, 0)
        fb.hline(0, 16, LAND_W, 0)
        # Left/right vertical anchor lines (outside all 3 partial strips!)
        fb.fill_rect(2, 24, 3, 96, 0)
        fb.fill_rect(291, 24, 3, 96, 0)

        base_phys = bytearray(FRAME_BYTES)
        transpose_land_to_phys(land_buf, base_phys)

        epd.set_cursor(0, 0)
        epd.cmd(0x24, base_phys)
        epd.set_cursor(0, 0)
        epd.cmd(0x26, base_phys)
        epd.cmd(0x22, (0xF7,))
        epd.cmd(0x20)
        otp_ms = epd.wait_busy_us(timeout_ms=8000, tag="otp_base") / 1000.0
        print("Baseline OTP canvas ready: {:.0f} ms\n".format(otp_ms))

        # 2) Prepare Mode 2 + Fast 30ms Wake
        epd.cmd(0x37, PARTIAL_OPT_37)
        wake_ms = epd.analog_on() / 1000.0
        print("Fast 30ms Analog Wake: {:.2f} ms".format(wake_ms))

        # 3 side-by-side strips, each MUX=64, identical ~180 ms black drive dose,
        # ALL using EOPT=0x07 during active ticks + L3=White (anti-gray!) + 1 clean EOPT=0x22 settle!
        # Strip tuple: (name, fr, ticks, x_start)
        strips = [
            ("FR4 (100Hz)", 4, 18,  16),  # 18 * 10.02 ms = 180.4 ms
            ("FR6 (150Hz)", 6, 27, 116),  # 27 *  6.68 ms = 180.4 ms
            ("FR7 (175Hz)", 7, 32, 216),  # 32 *  5.73 ms = 183.4 ms
        ]
        mux = 64

        for name, fr, n_ticks, start in strips:
            # Copy exact baseline strip into old_win & new_win so top labels stay Old=0,New=0 (0V)!
            off0 = start * ROW_BYTES
            off1 = (start + mux) * ROW_BYTES
            old_win = bytearray(base_phys[off0:off1])
            new_win = bytearray(base_phys[off0:off1])

            # Draw solid 48x72 black rectangle inside this strip:
            # Landscape X = start+8 .. start+55, Landscape Y = 32..103
            # Physical X = 127 - Y = 24..95 -> byte indices 3..11 (9 bytes = 72 px)
            for rel_x in range(8, 56):
                row_off = rel_x * ROW_BYTES
                for b in range(3, 12):
                    new_win[row_off + b] = 0x00  # Old=1, New=0 -> L2 (Black)

            epd.set_mux_and_start(mux, start)
            epd.set_window(0, start, EPD_PHYS_WIDTH - 1, start + mux - 1)

            # Active LUT: EOPT=0x07 (zero 40ms gap!), L0=0V, L1=White, L2=Black, L3=White (anti-gray!)
            lut_active = build_lut(
                pack_phases(_V_HOLD),
                pack_phases(_V_WHITE),
                pack_phases(_V_BLACK),
                pack_phases(_V_WHITE),
                tp_a=1, fr=fr
            )
            epd.load_lut(lut_active, eopt=0x07)

            t0 = utime.ticks_us()
            for _ in range(n_ticks):
                epd.set_cursor(0, start)
                epd.cmd(0x26, old_win)
                epd.set_cursor(0, start)
                epd.cmd(0x24, new_win)
                epd.tick_us()
            active_ms = utime.ticks_diff(utime.ticks_us(), t0) / 1000.0

            # Clean discharge settle: 1 neutral tick with EOPT=0x22 (all pixels Old==New, L0=L3=0V)
            lut_end = build_lut(
                pack_phases(_V_HOLD), pack_phases(_V_HOLD),
                pack_phases(_V_HOLD), pack_phases(_V_HOLD),
                tp_a=1, fr=fr
            )
            epd.load_lut(lut_end, eopt=0x22)
            epd.set_cursor(0, start)
            epd.cmd(0x26, new_win)
            epd.set_cursor(0, start)
            epd.cmd(0x24, new_win)
            end_ms = epd.tick_us() / 1000.0

            print("  {} | {:2d} ticks (EOPT=0x07) = {:6.1f} ms ({:5.2f} ms/tick) | settle={:.1f} ms".format(
                name, n_ticks, active_ms, active_ms / n_ticks, end_ms
            ))

        # Power down analog cleanly so screen rests in true bistable zero-power state
        epd.analog_off()

        print("\n" + "=" * 66)
        print("  PLEASE INSPECT THE 3 LABELED BLACK SQUARES FOR 10 SECONDS:")
        print("  1. Darkness : Compare FR4 (100Hz) vs FR6 (150Hz) vs FR7 (175Hz).")
        print("  2. Stability: Do they STAY jet-black after stopping (no fading)?")
        print("  3. Whiteness: Are white areas ABOVE & BELOW each square pure white?")
        print("  4. Anchors  : Are left/right edge bars & top labels crisp?")
        print("=" * 66)

    finally:
        try:
            epd.analog_off()
            epd.set_mux_and_start(296, 0)
            epd.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
        except Exception as e:
            print("Cleanup warning:", e)


if __name__ == "__main__":
    main()
