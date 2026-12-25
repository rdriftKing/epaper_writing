# *****************************************************************************
# * | File        : Pico_ePaper_Handwriting.py
# * | Target      : Raspberry Pi Pico / Pico 2 W + Waveshare 2.9" CapTouch e-Paper
# * | Orientation : Landscape (296 x 128)
# * | Controls    :
# * |   KEY0 (GP2)  -> Clear screen (Full refresh to remove ghosting)
# * |   KEY1 (GP3)  -> Normal Handwriting Mode (Ultra-fast ~110ms + auto-darken)
# * |   KEY2 (GP15) -> Trail Mode (Ultra-fast draw + local pixel-level deep erase)
# * |
# * | Speed & Quality Architecture:
# * |   1. @micropython.viper native ARM transpose (< 0.3 ms) + 16 MHz bulk SPI
# * |   2. Persistent partial session (0x22 0x0C) + auto idle power-down (0x03)
# * |   3. Dynamic 4-LUT Engine (< 1 ms LUT swap, no reset):
# * |        - WF_DRAW_ULTRA    : 4 frames (~110 ms) white->black + 1-frame B->B
# * |                             auto-darken on previous strokes while writing
# * |        - WF_DARKEN_FINISH : 1-shot post-stroke darken after 300 ms pause
# * |        - WF_ERASE_CLEAN   : pixel-level 1W->2B->10W local deep erase ONLY
# * |                             on expiring L1 (B->W) pixels (zero bg flash)
# * |        - WF_WHITE_POLISH  : 1-shot post-erase +6-frame pure White sweep on
# * |                             L3 (W->W) to eliminate any lingering ghosting!
# *****************************************************************************

from machine import Pin, SPI, I2C
import framebuf
import utime

# =============================================================================
# User Configuration
# =============================================================================
LANDSCAPE_WIDTH   = 296     # Horizontal pixels (X: 0..295)
LANDSCAPE_HEIGHT  = 128     # Vertical pixels   (Y: 0..127)
EPD_PHYS_WIDTH    = 128     # Panel physical width
EPD_PHYS_HEIGHT   = 296     # Panel physical height
TOOLBAR_HEIGHT    = 16      # Top status bar height (Y: 0..15)

BRUSH_SIZE        = 2       # 2x2 pixel pen thickness
TRAIL_TTL_MS      = 2000    # Trail lifetime in ms (2.0 seconds)
MAX_TRAIL_SEGS    = 450     # Safety cap for trail queue
STROKE_TIMEOUT_MS = 45      # Lift pen if no touch event for > 45 ms
MAX_STEP_DIST     = 45      # Break stroke if single jump > 45 px (Manhattan)
DARKEN_DELAY_MS   = 300     # Auto-darken last stroke after 300 ms pause (KEY1)
KEY_DEBOUNCE_MS   = 200     # Button debounce interval
IDLE_POWERDOWN_MS = 1200    # Turn off EPD analog/clock after 1.2 s idle

SPI_BAUDRATE      = 16_000_000  # SSD1680 supports up to 20 MHz SPI write
I2C_FREQ          = 100_000

# Colors (SSD1680: bit 1 = White, bit 0 = Black)
COLOR_BLACK       = 0
COLOR_WHITE       = 1

# Modes
MODE_DRAW         = 1       # KEY1: Normal persistent handwriting
MODE_TRAIL        = 2       # KEY2: Fading trail handwriting

# =============================================================================
# Hardware Pin Map (Waveshare Pico-CapTouch-ePaper-2.9)
# =============================================================================
RST_PIN           = 12
DC_PIN            = 8
CS_PIN            = 9
BUSY_PIN          = 13

TRST_PIN          = 16
INT_PIN           = 17
TOUCH_I2C_ADDR    = 0x48

KEY0_PIN          = 2       # Clear
KEY1_PIN          = 3       # Normal Draw Mode
KEY2_PIN          = 15      # Trail Mode

# =============================================================================
# 3-LUT Waveform Table Set (153 bytes each for SSD1680 command 0x32)
# Voltage encoding per 2-bit phase: 00=Hold(0V), 01=Black(VSH1), 10=White(VSL)
# =============================================================================

# 1) WF_DRAW_ULTRA (4 frames total: Group0=3, Group1=1 -> ~110 ms)
#    - L2 (W->B): 3+1 = 4 frames Black for ultra-fast stroke appearance
#    - L0 (B->B): 0+1 = 1 frame Black -> silently darkens prior strokes as you write!
#    - L3 (W->W): 0+1 = 1 gentle frame White hold
WF_DRAW_ULTRA = bytes([
    0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L0 B->B
    0x80, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L1 B->W
    0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L2 W->B
    0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L3 W->W
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L4 VCOM
    0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # Group 0: TP0A = 3 frames
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # Group 1: TP1A = 1 frame
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,
])

# 2) WF_DARKEN_FINISH (5 frames total: Group0=4, Group1=1 -> ~135 ms)
#    Fired ONCE after lifting pen for 300 ms in KEY1 mode so the very last stroke
#    becomes jet-black without flashing the white background (L3 stays calm).
WF_DARKEN_FINISH = bytes([
    0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L0 B->B (+5 frames Black!)
    0x80, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L1 B->W
    0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L2 W->B
    0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L3 W->W (calm)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L4 VCOM
    0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # Group 0: TP0A = 4 frames
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # Group 1: TP1A = 1 frame
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,
])

# 3) WF_ERASE_CLEAN (13 frames total: Group0 = 1W + 2B + 9W, Group1 = 1W -> ~315 ms)
#    SSD1680 Group timing 7-byte layout: [TP_A, TP_B, SR_AB, TP_C, TP_D, SR_CD, RP]
#    Pixel-level local deep clean:
#    - L1 (B->W, expiring stroke pixels ONLY): 0x98 = White(1) -> Black(2) -> White(9) + White(1)
#      Shakes loose stubborn black particles locally and finishes with 10 solid frames of White!
#    - L3 (W->W, untouched white background): 0x00 during Group 0 -> ZERO screen flash!
#    - L2 (W->B, new strokes drawn during erase): 0x04 = Black(9) + Black(1)
#    - L0 (B->B, surviving strokes): 0x00 during Group 0, +1 frame Black polish in Group 1
WF_ERASE_CLEAN = bytes([
    0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L0 B->B
    0x98, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L1 B->W (1W->2B->10W)
    0x04, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L2 W->B (10B)
    0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L3 W->W (no flash!)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L4 VCOM
    0x01, 0x02, 0x00, 0x09, 0x00, 0x00, 0x00,  # Group 0: TP_A=1, TP_B=2, SR_AB=0, TP_C=9!
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # Group 1: TP1A = 1 frame polish
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,
])

# 4) WF_WHITE_POLISH (6 frames total: Group0 = 5W, Group1 = 1W -> ~160 ms)
#    Fired ONCE automatically right after WF_ERASE_CLEAN finishes (mode switch or
#    trail disappearance). Sweeps +6 solid frames of pure White onto L3 (W->W)
#    without touching surviving black strokes (L0=0x00) and with ZERO screen flash,
#    wiping away any residual gray ghosting completely!
WF_WHITE_POLISH = bytes([
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L0 B->B (hold)
    0x80, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L1 B->W
    0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L2 W->B
    0x80, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L3 W->W (+6 frames White!)
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # L4 VCOM
    0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # Group 0: TP_A = 5 frames
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  # Group 1: TP_A = 1 frame
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,
])

# Display option bytes for command 0x37 (enables Ping-Pong partial refresh)
PARTIAL_OPT_37 = bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00])


# =============================================================================
# Native Viper Transpose (~0.15 ms on Pico 2 W) with Pure-Python Fallback
# =============================================================================
try:
    import micropython

    @micropython.viper
    def _transpose_fast(src: ptr8, dst: ptr8):
        page = 0
        while page < 16:
            src_base = page * 296
            dst_idx = 15 - page
            x = 0
            while x < 296:
                dst[dst_idx] = src[src_base + x]
                dst_idx += 16
                x += 1
            page += 1
    _VIPER_ENABLED = True
except Exception:
    def _transpose_fast(src, dst):
        for page in range(16):
            src_base = page * 296
            dst_idx = 15 - page
            for x in range(296):
                dst[dst_idx] = src[src_base + x]
                dst_idx += 16
    _VIPER_ENABLED = False


# =============================================================================
# Shared Hardware Interface
# =============================================================================
class HardwareConfig:
    def __init__(self, i2c_addr=TOUCH_I2C_ADDR):
        # Keep RST and TRST HIGH by default so neither chip is held in reset
        self.reset_pin = Pin(RST_PIN, Pin.OUT, value=1)
        self.busy_pin  = Pin(BUSY_PIN, Pin.IN)
        self.cs_pin    = Pin(CS_PIN, Pin.OUT, value=1)

        self.trst_pin  = Pin(TRST_PIN, Pin.OUT, value=1)
        self.int_pin   = Pin(INT_PIN, Pin.IN)

        self.key0      = Pin(KEY0_PIN, Pin.IN, Pin.PULL_UP)
        self.key1      = Pin(KEY1_PIN, Pin.IN, Pin.PULL_UP)
        self.key2      = Pin(KEY2_PIN, Pin.IN, Pin.PULL_UP)

        # Initialize SPI1 first; DC_PIN (GP8) shares default SPI1 MISO so
        # it MUST be configured as Pin.OUT right AFTER SPI(1) init.
        self.spi = SPI(1)
        self.spi.init(baudrate=SPI_BAUDRATE)
        self.dc_pin = Pin(DC_PIN, Pin.OUT, value=0)

        self.address = i2c_addr
        self.i2c = I2C(1, scl=Pin(7), sda=Pin(6), freq=I2C_FREQ)

        # Optional onboard LED for heartbeat feedback
        try:
            self.led = Pin("LED", Pin.OUT)
        except Exception:
            self.led = None

        self._one_byte = bytearray(1)
        self._reg2     = bytearray(2)
        self._reg3     = bytearray(3)

    def spi_write_byte(self, val):
        self._one_byte[0] = val
        self.spi.write(self._one_byte)

    def spi_write_buf(self, buf):
        self.spi.write(buf)

    def i2c_write_reg(self, reg, val):
        self._reg3[0] = (reg >> 8) & 0xFF
        self._reg3[1] = reg & 0xFF
        self._reg3[2] = val & 0xFF
        self.i2c.writeto(self.address, self._reg3)

    def i2c_read_reg(self, reg, length):
        self._reg2[0] = (reg >> 8) & 0xFF
        self._reg2[1] = reg & 0xFF
        self.i2c.writeto(self.address, self._reg2)
        rbuf = bytearray(length)
        self.i2c.readfrom_into(self.address, rbuf)
        return rbuf


# =============================================================================
# 2.9" e-Paper Driver (Dynamic 3-LUT Continuous Partial Session)
# =============================================================================
class EPD_2in9_Landscape:
    def __init__(self, hw):
        self.hw = hw
        self.width = LANDSCAPE_WIDTH    # 296
        self.height = LANDSCAPE_HEIGHT  # 128

        # Logical Landscape 296x128 framebuffer (MONO_VLSB)
        self.buffer = bytearray(self.width * self.height // 8)
        self.fb = framebuf.FrameBuffer(
            self.buffer, self.width, self.height, framebuf.MONO_VLSB
        )

        # Physical 128x296 buffer sent directly to SSD1680 RAM
        self._phys_buf = bytearray(EPD_PHYS_WIDTH * EPD_PHYS_HEIGHT // 8)

        # Active partial session & currently loaded LUT tracking
        self._partial_powered = False
        self._active_lut = None

    def is_partial_powered(self):
        return self._partial_powered

    def _transpose_to_phys(self, src):
        _transpose_fast(src, self._phys_buf)
        return self._phys_buf

    def is_busy(self):
        return self.hw.busy_pin.value() == 1

    def wait_busy(self, timeout_ms=4000):
        t0 = utime.ticks_ms()
        while self.hw.busy_pin.value() == 1:
            if utime.ticks_diff(utime.ticks_ms(), t0) > timeout_ms:
                print("WARNING: EPD BUSY timeout!")
                return False
            utime.sleep_ms(2)
        return True

    def reset(self):
        self.hw.reset_pin.value(1)
        utime.sleep_ms(30)
        self.hw.reset_pin.value(0)
        utime.sleep_ms(2)
        self.hw.reset_pin.value(1)
        utime.sleep_ms(30)

    def send_command(self, cmd):
        self.hw.dc_pin.value(0)
        self.hw.cs_pin.value(0)
        self.hw.spi_write_byte(cmd)
        self.hw.cs_pin.value(1)

    def send_data(self, data):
        self.hw.dc_pin.value(1)
        self.hw.cs_pin.value(0)
        self.hw.spi_write_byte(data)
        self.hw.cs_pin.value(1)

    def send_data_buf(self, buf):
        self.hw.dc_pin.value(1)
        self.hw.cs_pin.value(0)
        self.hw.spi_write_buf(buf)
        self.hw.cs_pin.value(1)

    def set_window(self, x_start, y_start, x_end, y_end):
        self.send_command(0x44)
        self.send_data((x_start >> 3) & 0xFF)
        self.send_data((x_end >> 3) & 0xFF)
        self.send_command(0x45)
        self.send_data(y_start & 0xFF)
        self.send_data((y_start >> 8) & 0xFF)
        self.send_data(y_end & 0xFF)
        self.send_data((y_end >> 8) & 0xFF)

    def set_cursor(self, x, y, wait=True):
        self.send_command(0x4E)
        self.send_data((x >> 3) & 0xFF)
        self.send_command(0x4F)
        self.send_data(y & 0xFF)
        self.send_data((y >> 8) & 0xFF)
        if wait:
            self.wait_busy()

    def init(self):
        self._partial_powered = False
        self._active_lut = None
        self.reset()
        self.wait_busy()

        self.send_command(0x12)  # SWRESET
        self.wait_busy()

        self.send_command(0x01)  # Driver output control (296 gates)
        self.send_data(0x27)
        self.send_data(0x01)
        self.send_data(0x00)

        self.send_command(0x11)  # Data entry mode: X inc, Y inc (0x03)
        self.send_data(0x03)

        self.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)

        self.send_command(0x21)  # Display update control
        self.send_data(0x00)
        self.send_data(0x80)

        self.set_cursor(0, 0)
        self.wait_busy()

    def display_base(self, image=None):
        """Full refresh (blocking). Writes both 0x24 and 0x26 RAM to clear ghosting."""
        if image is None:
            image = self.buffer
        phys = self._transpose_to_phys(image)

        self.set_cursor(0, 0)
        self.send_command(0x24)  # Write New RAM
        self.send_data_buf(phys)

        self.set_cursor(0, 0)
        self.send_command(0x26)  # Write Old RAM
        self.send_data_buf(phys)

        self.send_command(0x22)
        self.send_data(0xF7)
        self.send_command(0x20)
        self.wait_busy()
        self._partial_powered = False
        self._active_lut = None

    def _load_lut(self, lut):
        """Hot-swap 153-byte LUT SRAM in < 1 ms without resetting the panel."""
        if self._active_lut is lut:
            return
        self.send_command(0x32)
        self.send_data_buf(lut)
        self.wait_busy()
        self._active_lut = lut

    def _begin_partial_session(self, lut):
        """One-time partial session setup: wake panel, enable Ping-Pong, power up 0xC0."""
        self.hw.reset_pin.value(0)
        utime.sleep_us(200)
        self.hw.reset_pin.value(1)

        self._active_lut = None
        self._load_lut(lut)

        self.send_command(0x37)
        self.send_data_buf(PARTIAL_OPT_37)

        self.send_command(0x3C)
        self.send_data(0x80)

        # Turn ON clock & analog once for the active session
        self.send_command(0x22)
        self.send_data(0xC0)
        self.send_command(0x20)
        self.wait_busy()

        self.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
        self._partial_powered = True

    def end_partial_session(self):
        """Safely power down analog charge pump & clock (0x03) when idle."""
        if not self._partial_powered:
            return
        self.wait_busy()
        self.send_command(0x22)
        self.send_data(0x03)     # Disable Analog + Disable Clock
        self.send_command(0x20)
        self.wait_busy()
        self._partial_powered = False
        self._active_lut = None

    def display_partial_async(self, image=None, lut=WF_DRAW_ULTRA):
        """
        Non-blocking partial refresh with hot-swappable LUT:
        - WF_DRAW_ULTRA    : ~110 ms fast black drawing
        - WF_DARKEN_FINISH : ~135 ms 1-shot post-stroke darken
        - WF_ERASE_CLEAN   : ~320 ms local pixel-level W->B->W deep erase
        """
        if self.is_busy():
            return False
        if image is None:
            image = self.buffer

        if not self._partial_powered:
            self._begin_partial_session(lut)
        else:
            self._load_lut(lut)

        phys = self._transpose_to_phys(image)
        self.set_cursor(0, 0, wait=False)
        self.send_command(0x24)
        self.send_data_buf(phys)

        # Mode 2 Display ONLY (0x0C): keep Analog & Clock ON for rapid follow-up frames
        self.send_command(0x22)
        self.send_data(0x0C)
        self.send_command(0x20)
        return True

    def sleep(self):
        self.end_partial_session()
        self.send_command(0x10)
        self.send_data(0x01)
        utime.sleep_ms(100)


# =============================================================================
# Capacitive Touch Controller (ICNT86) - Native Landscape Coordinates
# =============================================================================
class ICNT86_Landscape:
    def __init__(self, hw):
        self.hw = hw
        self._irq_flag = False

    def _on_irq(self, pin):
        self._irq_flag = True

    def reset(self):
        self.hw.trst_pin.value(1)
        utime.sleep_ms(100)
        self.hw.trst_pin.value(0)
        utime.sleep_ms(100)
        self.hw.trst_pin.value(1)
        utime.sleep_ms(100)

    def init(self):
        self.reset()
        for attempt in range(3):
            try:
                ver = self.hw.i2c_read_reg(0x000A, 4)
                print("ICNT86 Version:", [hex(b) for b in ver])
                break
            except OSError as e:
                print("ICNT86 read retry", attempt + 1, e)
                utime.sleep_ms(100)
        self._irq_flag = False
        self.hw.int_pin.irq(trigger=Pin.IRQ_FALLING, handler=self._on_irq)

    def read_touch(self):
        """
        Returns (x, y, event_id) in landscape coords (x: 0..295, y: 0..127),
        event_id: 1=Down, 2=Move, 3=Stay, 4=Up/Lift, or None.
        """
        if not self._irq_flag and self.hw.int_pin.value() != 0:
            return None
        self._irq_flag = False

        try:
            status = self.hw.i2c_read_reg(0x1001, 1)
            touch_count = status[0]
            if touch_count < 1 or touch_count > 5:
                self.hw.i2c_write_reg(0x1001, 0x00)
                return None

            data = self.hw.i2c_read_reg(0x1002, touch_count * 7)
            self.hw.i2c_write_reg(0x1001, 0x00)
        except OSError:
            return None

        x = (data[2] << 8) | data[1]
        y = (data[4] << 8) | data[3]
        event_id = data[6]

        if x < 0:
            x = 0
        elif x >= LANDSCAPE_WIDTH:
            x = LANDSCAPE_WIDTH - 1
        if y < 0:
            y = 0
        elif y >= LANDSCAPE_HEIGHT:
            y = LANDSCAPE_HEIGHT - 1

        return (x, y, event_id)


# =============================================================================
# Handwriting Application
# =============================================================================
class HandwritingApp:
    def __init__(self):
        self.hw = HardwareConfig()
        self.epd = EPD_2in9_Landscape(self.hw)
        self.tp = ICNT86_Landscape(self.hw)

        # Persistent layer for KEY1 (Normal Draw Mode)
        self.static_buf = bytearray(LANDSCAPE_WIDTH * LANDSCAPE_HEIGHT // 8)
        self.static_fb = framebuf.FrameBuffer(
            self.static_buf, LANDSCAPE_WIDTH, LANDSCAPE_HEIGHT, framebuf.MONO_VLSB
        )

        # Timed stroke queue for KEY2 (Trail Mode): [(created_ms, x0, y0, x1, y1), ...]
        self.trail = []

        self.mode = MODE_DRAW
        self.dirty = False
        self._pending_erase = False     # True -> next refresh uses WF_ERASE_CLEAN
        self._need_white_polish = False # True -> 1-shot WF_WHITE_POLISH after erase
        self._need_darken = False       # True -> 1-shot WF_DARKEN_FINISH after pen pause

        # Stroke, darken & idle tracking
        self.last_pt = None
        self.last_touch_ms = 0
        self.last_draw_ms = 0
        self.last_refresh_ms = 0
        self._refresh_start_ms = None
        self._refresh_tag = ""
        self._frame_count = 0

        # Button edge detection (1 = released, 0 = pressed)
        self.prev_keys = [1, 1, 1]
        self.last_key_ms = 0

    def _blink_led(self, state):
        if self.hw.led is not None:
            self.hw.led.value(state)

    def _draw_thick_line(self, fb, x0, y0, x1, y1, color=COLOR_BLACK, size=BRUSH_SIZE):
        max_x = LANDSCAPE_WIDTH - size
        min_y = TOOLBAR_HEIGHT
        max_y = LANDSCAPE_HEIGHT - size

        x0 = min(max(x0, 0), max_x)
        x1 = min(max(x1, 0), max_x)
        y0 = min(max(y0, min_y), max_y)
        y1 = min(max(y1, min_y), max_y)

        if x0 == x1 and y0 == y1:
            fb.fill_rect(x0, y0, size, size, color)
            return

        fb.line(x0, y0, x1, y1, color)
        if size >= 2:
            fb.line(x0 + 1, y0, x1 + 1, y1, color)
            fb.line(x0, y0 + 1, x1, y1 + 1, color)
            fb.line(x0 + 1, y0 + 1, x1 + 1, y1 + 1, color)

    def _draw_toolbar(self, fb):
        fb.fill_rect(0, 0, LANDSCAPE_WIDTH, TOOLBAR_HEIGHT, COLOR_WHITE)
        fb.hline(0, TOOLBAR_HEIGHT - 1, LANDSCAPE_WIDTH, COLOR_BLACK)

        fb.text("K0:CLR", 4, 4, COLOR_BLACK)

        if self.mode == MODE_DRAW:
            fb.fill_rect(64, 1, 64, 13, COLOR_BLACK)
            fb.text("K1:DRAW", 68, 4, COLOR_WHITE)
        else:
            fb.rect(64, 1, 64, 13, COLOR_BLACK)
            fb.text("K1:DRAW", 68, 4, COLOR_BLACK)

        if self.mode == MODE_TRAIL:
            fb.fill_rect(136, 1, 96, 13, COLOR_BLACK)
            fb.text("K2:TRAIL 2s", 140, 4, COLOR_WHITE)
        else:
            fb.rect(136, 1, 96, 13, COLOR_BLACK)
            fb.text("K2:TRAIL 2s", 140, 4, COLOR_BLACK)

        fb.text("ULTRA", 252, 4, COLOR_BLACK)

    def _recomposite(self):
        self.epd.buffer[:] = self.static_buf
        for _, x0, y0, x1, y1 in self.trail:
            self._draw_thick_line(self.epd.fb, x0, y0, x1, y1, COLOR_BLACK, BRUSH_SIZE)
        self._draw_toolbar(self.epd.fb)
        self.dirty = True

    def clear_all(self, wait_prev=True):
        """KEY0: Wipe permanent strokes + trail and do a full refresh to clean ghosting."""
        print("KEY0 -> Clear screen (Full refresh)")
        self._blink_led(1)
        self.trail.clear()
        self.last_pt = None
        self._pending_erase = False
        self._need_white_polish = False
        self._need_darken = False
        self._refresh_start_ms = None
        self.static_fb.fill(COLOR_WHITE)
        self.epd.buffer[:] = self.static_buf
        self._draw_toolbar(self.epd.fb)

        if wait_prev:
            self.epd.end_partial_session()
            self.epd.wait_busy()
        self.epd.init()
        self.epd.display_base(self.epd.buffer)
        self.dirty = False
        self._blink_led(0)

    def set_mode(self, new_mode):
        if self.mode == new_mode:
            return
        self.mode = new_mode
        self.last_pt = None
        self._need_darken = False
        mode_name = "DRAW (Ultra ~110ms + Auto-Darken)" if new_mode == MODE_DRAW else "TRAIL (2.0s + Local Deep Erase)"
        print("Mode switched ->", mode_name)
        self._draw_toolbar(self.epd.fb)
        # Use clean erase LUT once so previous inverted mode badge clears spotless white
        self._pending_erase = True
        self.dirty = True

    def _poll_keys(self, now_ms):
        cur = [
            self.hw.key0.value(),
            self.hw.key1.value(),
            self.hw.key2.value(),
        ]
        pressed = None
        if utime.ticks_diff(now_ms, self.last_key_ms) >= KEY_DEBOUNCE_MS:
            for idx in range(3):
                if self.prev_keys[idx] == 1 and cur[idx] == 0:
                    pressed = idx
                    self.last_key_ms = now_ms
                    break
        self.prev_keys = cur

        if pressed == 0:
            self.clear_all(wait_prev=True)
        elif pressed == 1:
            self.set_mode(MODE_DRAW)
        elif pressed == 2:
            self.set_mode(MODE_TRAIL)

    def _poll_touch(self, now_ms):
        touch = self.tp.read_touch()
        if touch is None:
            if self.last_pt is not None:
                if utime.ticks_diff(now_ms, self.last_touch_ms) > STROKE_TIMEOUT_MS:
                    self.last_pt = None
            return

        x, y, event_id = touch
        self.last_touch_ms = now_ms

        if event_id == 4:
            self.last_pt = None
            return

        if y < TOOLBAR_HEIGHT:
            self.last_pt = None
            return

        if event_id == 1 or self.last_pt is None:
            x0, y0 = x, y
        else:
            x0, y0 = self.last_pt
            if x0 == x and y0 == y:
                if self.mode == MODE_TRAIL and self.trail:
                    _, sx0, sy0, sx1, sy1 = self.trail[-1]
                    self.trail[-1] = (now_ms, sx0, sy0, sx1, sy1)
                return
            # Break stroke on sudden large jump (fast lift & tap without event_id==4)
            if abs(x - x0) + abs(y - y0) > MAX_STEP_DIST:
                x0, y0 = x, y

        self.last_pt = (x, y)
        self.last_draw_ms = now_ms

        if self.mode == MODE_DRAW:
            self._draw_thick_line(self.static_fb, x0, y0, x, y, COLOR_BLACK, BRUSH_SIZE)
            self._draw_thick_line(self.epd.fb, x0, y0, x, y, COLOR_BLACK, BRUSH_SIZE)
            self.dirty = True
            self._need_darken = True
        else:
            if len(self.trail) >= MAX_TRAIL_SEGS:
                del self.trail[:32]
            self.trail.append((now_ms, x0, y0, x, y))
            self._draw_thick_line(self.epd.fb, x0, y0, x, y, COLOR_BLACK, BRUSH_SIZE)
            self.dirty = True

    def _update_trail_expiry(self, now_ms):
        if not self.trail:
            return
        expired = 0
        for seg in self.trail:
            if utime.ticks_diff(now_ms, seg[0]) >= TRAIL_TTL_MS:
                expired += 1
            else:
                break
        if expired > 0:
            del self.trail[:expired]
            self._recomposite()
            # Trigger local pixel-level W->B->W deep erase for the expiring pixels!
            self._pending_erase = True

    def _trigger_partial(self, now_ms, lut, tag):
        if self.epd.display_partial_async(self.epd.buffer, lut=lut):
            self.last_refresh_ms = now_ms
            self._refresh_start_ms = now_ms
            self._refresh_tag = tag
            return True
        return False

    def run(self):
        utime.sleep_ms(100)
        print("1/3 Initializing e-Paper (296x128, Viper={}, SPI={}MHz, 3-LUT Ultra)...".format(
            _VIPER_ENABLED, SPI_BAUDRATE // 1_000_000
        ))
        self.clear_all(wait_prev=False)
        print("2/3 Initializing ICNT86 Touch...")
        self.tp.init()
        print("3/3 Ready! KEY0=Clear | KEY1=Ultra Draw | KEY2=Trail + Local Deep Erase")

        while True:
            now_ms = utime.ticks_ms()

            # 1. Check physical buttons (KEY0 / KEY1 / KEY2)
            self._poll_keys(now_ms)

            # 2. Sample capacitive touch continuously (even while panel is refreshing)
            self._poll_touch(now_ms)

            # 3. Expire old trail segments (> 2.0 s) and flag local deep erase
            self._update_trail_expiry(now_ms)

            # 4. Dynamic 3-LUT partial refresh scheduler
            if not self.epd.is_busy():
                if self._refresh_start_ms is not None:
                    elapsed = utime.ticks_diff(now_ms, self._refresh_start_ms)
                    self._refresh_start_ms = None
                    self._frame_count += 1
                    if self._frame_count <= 5 or self._frame_count % 15 == 0 or self._refresh_tag != "DRAW":
                        print("Partial [{}] #{}: {} ms".format(self._refresh_tag, self._frame_count, elapsed))

                if self.dirty:
                    if self._pending_erase:
                        if self._trigger_partial(now_ms, WF_ERASE_CLEAN, "ERASE"):
                            self.dirty = False
                            self._pending_erase = False
                            self._need_white_polish = True
                    else:
                        if self._trigger_partial(now_ms, WF_DRAW_ULTRA, "DRAW"):
                            self.dirty = False
                elif self._need_white_polish:
                    # 1-shot post-erase pure white sweep to completely eliminate ghosting
                    if self._trigger_partial(now_ms, WF_WHITE_POLISH, "POLISH"):
                        self._need_white_polish = False
                elif self._need_darken and self.last_pt is None:
                    # 1-shot finish darken for the last stroke after 300 ms pen pause
                    if utime.ticks_diff(now_ms, self.last_draw_ms) >= DARKEN_DELAY_MS:
                        if self._trigger_partial(now_ms, WF_DARKEN_FINISH, "DARKEN"):
                            self._need_darken = False
                elif self.epd.is_partial_powered():
                    # Safe idle power-down after 1.2 s inactivity
                    if utime.ticks_diff(now_ms, self.last_refresh_ms) >= IDLE_POWERDOWN_MS:
                        self.epd.end_partial_session()

            utime.sleep_ms(1)


if __name__ == "__main__":
    app = HandwritingApp()
    app.run()
