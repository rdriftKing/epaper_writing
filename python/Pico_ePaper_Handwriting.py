# *****************************************************************************
# * | File        : Pico_ePaper_Handwriting.py
# * | Target      : Raspberry Pi Pico / Pico 2 W + Waveshare 2.9" CapTouch e-Paper
# * | Orientation : Landscape (296 x 128)
# * | Controls    :
# * |   KEY0 (GP2)  -> Clear screen (Full refresh with tunable phases & cycles)
# * |   KEY1 (GP3)  -> Normal Handwriting Mode (Fast draw + tunable auto-darken)
# * |   KEY2 (GP15) -> Per-Pixel Trail Mode (Interpolated pixel fade + deep erase)
# *****************************************************************************

from machine import Pin, SPI, I2C
from array import array
import framebuf
import utime

# =============================================================================
# ★★★ 驅動與手寫參數集中調校區（所有時間、幀數、次數皆在此統一修改）★★★
# 備註：SSD1680 在預設幀率 LUT_FRAME_RATE = 2 下，每 1 幀 (frame) ≈ 24 ms
#       實際單幀耗時 ≈ (總幀數 × 24 ms) + 15 ms 固定開銷
# =============================================================================

# --- [1] 基本畫布、筆刷、觸控與匯流排參數 ---
LANDSCAPE_WIDTH           = 296         # 橫向寬度 (px)
LANDSCAPE_HEIGHT          = 128         # 橫向高度 (px)
TOOLBAR_HEIGHT            = 16          # 頂端狀態列高度 (px)
BRUSH_SIZE                = 2           # 筆跡粗細 (px，2 = 2x2)
STROKE_TIMEOUT_MS         = 45          # 抬筆斷筆逾時 (ms)
MAX_STEP_DIST             = 45          # 單步位移超過此像素自動斷筆 (px)
KEY_DEBOUNCE_MS           = 200         # 實體按鍵去彈跳時間 (ms)
IDLE_POWERDOWN_MS         = 1200        # 閒置多久關閉面板高壓電源保護螢幕 (ms)
SPI_BAUDRATE              = 16_000_000  # SPI 傳輸頻率 (Hz，SSD1680 最高 20 MHz)
I2C_FREQ                  = 100_000     # 觸控晶片 I2C 頻率 (Hz)
LUT_FRAME_RATE            = 2           # 波形幀率代碼 (0~7，預設 2 ≈ 42 Hz ≈ 24 ms/幀)

# --- [2] KEY0 CLEAR 全刷清除參數（各動作階段時間與次數）---
CLEAR_USE_OTP             = False       # True=改用晶片內建 OTP 全刷；False=套用下方自訂階段
CLEAR_RESET_HOLD_MS       = 30          # 硬體 Reset 前後穩定等待時間 (ms)
CLEAR_RESET_LOW_MS        = 2           # 硬體 Reset 低電位脈衝時間 (ms)
CLEAR_PHASE_BLACK_FRAMES  = 12          # 階段 A：全畫面拉黑時間 (幀數，12 ≈ 290 ms)
CLEAR_PHASE_WHITE_FRAMES  = 12          # 階段 B：全畫面拉白時間 (幀數，12 ≈ 290 ms)
CLEAR_FLASH_CYCLES        = 2           # (全黑→全白) 震盪清洗次數 (次，對應 SR_AB = 次數 - 1)
CLEAR_FINAL_SETTLE_FRAMES = 10          # 階段 C：最終定型時間 (幀數，把文字定黑/背景定白)
CLEAR_PASS_COUNT          = 1           # 按一次 KEY0 重複執行幾次完整清除 (次)

# --- [3] KEY1 手寫筆跡出現與加深驅動參數 ---
# 3-1 筆跡出現（手寫進行中每次局部刷新）
DRAW_PHASE_A_FRAMES       = 2           # 階段 A：僅驅動新筆跡 (W->B) 的時間 (幀數)
DRAW_PHASE_B_FRAMES       = 2           # 階段 B：同時驅動新筆跡 + 舊筆跡補黑 + 白底補白 (幀數)
                                        #   → 新筆跡每次吃 (A + B) = 4 幀 (~110 ms)
                                        #   → 舊筆跡在後續每幀順便吃 B = 2 幀補黑
DRAW_REPEAT_CYCLES        = 1           # 單次手寫驅動 (A+B) 重複次數 (次，1 = 不重複)
DRAW_INFLIGHT_DARKEN      = True        # True=邊寫邊對舊筆跡 (L0) 補黑；False=不邊寫邊補
DRAW_INFLIGHT_WHITE       = True        # True=邊寫邊對白底 (L3) 補白；False=不驅動白底

# 3-2 停筆自動收尾補黑（抬筆後補深最後一筆）
DARKEN_ENABLE             = True        # 是否啟用停筆自動補黑
DARKEN_DELAY_MS           = 60          # 抬筆後等待多久觸發補黑 (ms)
DARKEN_BLACK_FRAMES       = 4           # 單次補黑驅動總時間 (幀數，4 ≈ 110 ms)
DARKEN_WHITE_HOLD_FRAMES  = 1           # 補黑同時給白底的補白時間 (幀數，0 ~ DARKEN_BLACK_FRAMES)
DARKEN_PASS_COUNT         = 1           # 停筆後連續執行補黑次數 (次)

# --- [4] KEY2 TRAIL 拖曳模式與局部清除驅動參數 ---
TRAIL_TTL_MS              = 2000        # 筆跡存活時間，超過即逐像素消失 (ms)
TRAIL_CAP                 = 8192        # 逐像素環狀暫存容量 (須為 2 的次方，8192 約 56 KB)

# 4-1 局部去殘影擦除（僅針對正在消失的 L1 黑→白 像素，白底 L3 不閃）
ERASE_PRE_WHITE_FRAMES    = 1           # 階段 A：預洗白時間 (幀數)
ERASE_SHAKE_BLACK_FRAMES  = 2           # 階段 B：反向拉黑搖鬆粒子時間 (幀數，0 = 不反向)
ERASE_SHAKE_CYCLES        = 1           # (預洗白→拉黑搖鬆) 重複次數 (次，對應 SR_AB = 次數 - 1)
ERASE_FINAL_WHITE_FRAMES  = 6           # 階段 C：強白主清除時間 (幀數)
ERASE_POLISH_TAIL_FRAMES  = 1           # 尾段 (Group 1) 額外補白與補黑時間 (幀數，0 = 關閉)
ERASE_PASS_COUNT          = 1           # 每次觸發擦除執行幾次 ERASE 波形 (次)

# 4-2 擦除後自動白底拋光（對 L3 白→白 補白，徹底消殘影、不閃屏）
POLISH_ENABLE             = True        # 是否在擦除 / 切換模式結束後自動補白收尾
POLISH_WHITE_FRAMES       = 5           # 主補白時間 (幀數)
POLISH_TAIL_FRAMES        = 1           # 尾段補白時間 (幀數，5 + 1 = 6 幀 ≈ 160 ms)
POLISH_PASS_COUNT         = 1           # 自動補白連續執行次數 (次)

# --- [5] SSD1680 自訂 LUT 類比驅動電壓（對應 0x3F, 0x03, 0x04, 0x2C）---
EPD_V_EOPT                = 0x22
EPD_V_VGH                 = 0x17
EPD_V_VSH1                = 0x41
EPD_V_VSH2                = 0xB0
EPD_V_VSL                 = 0x32
EPD_V_VCOM                = 0x36

# =============================================================================
# 固定硬體常數與腳位定義 (Waveshare Pico-CapTouch-ePaper-2.9)
# =============================================================================
EPD_PHYS_WIDTH    = 128
EPD_PHYS_HEIGHT   = 296
TRAIL_MASK        = TRAIL_CAP - 1

COLOR_BLACK       = 0
COLOR_WHITE       = 1

MODE_DRAW         = 1       # KEY1: 一般手寫
MODE_TRAIL        = 2       # KEY2: 逐像素拖曳模式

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

# Display option bytes for command 0x37 (enables Ping-Pong partial refresh)
PARTIAL_OPT_37 = bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00])


# =============================================================================
# SSD1680 LUT 動態建構器（依上方可調參數自動產生 153-byte 波形表）
# =============================================================================
_V_HOLD  = 0  # 00: 0 V (不驅動)
_V_BLACK = 1  # 01: VSH1 (拉黑)
_V_WHITE = 2  # 10: VSL  (拉白)


def _pack_phases(pa=0, pb=0, pc=0, pd=0):
    """Pack 4 x 2-bit phase voltages into one SSD1680 VS byte."""
    return ((pa & 3) << 6) | ((pb & 3) << 4) | ((pc & 3) << 2) | (pd & 3)


def _build_lut(groups, frame_rate=None):
    """
    Build a 153-byte SSD1680 LUT for command 0x32.
    Each group tuple:
      (l0, l1, l2, l3, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp)
    SSD1680 timing 7-byte layout per group:
      [TP_A, TP_B, SR_AB, TP_C, TP_D, SR_CD, RP]
    """
    if frame_rate is None:
        frame_rate = LUT_FRAME_RATE
    lut = bytearray(153)
    for g_idx, g in enumerate(groups):
        l0, l1, l2, l3, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp = g
        lut[0  + g_idx] = l0 & 0xFF   # L0: Black -> Black
        lut[12 + g_idx] = l1 & 0xFF   # L1: Black -> White
        lut[24 + g_idx] = l2 & 0xFF   # L2: White -> Black
        lut[36 + g_idx] = l3 & 0xFF   # L3: White -> White
        # L4 (VCOM, offset 48..59) stays 0x00
        t_off = 60 + g_idx * 7
        lut[t_off + 0] = tp_a & 0xFF
        lut[t_off + 1] = tp_b & 0xFF
        lut[t_off + 2] = sr_ab & 0xFF
        lut[t_off + 3] = tp_c & 0xFF
        lut[t_off + 4] = tp_d & 0xFF
        lut[t_off + 5] = sr_cd & 0xFF
        lut[t_off + 6] = rp & 0xFF

    fr_nibble = frame_rate & 0x07
    fr_byte = (fr_nibble << 4) | fr_nibble
    for i in range(144, 150):
        lut[i] = fr_byte
    return bytes(lut)


def build_all_luts():
    """Generate all 5 waveform LUTs from the centralized tunable config above."""
    # 1) WF_CLEAR_CUSTOM: Full-screen flash clear (Black <-> White cycles -> Settle)
    clear_cycles = max(1, CLEAR_FLASH_CYCLES)
    wf_clear = _build_lut([
        (
            _pack_phases(_V_BLACK, _V_WHITE, _V_BLACK),  # L0 -> ends Black
            _pack_phases(_V_BLACK, _V_WHITE, _V_WHITE),  # L1 -> ends White
            _pack_phases(_V_BLACK, _V_WHITE, _V_BLACK),  # L2 -> ends Black
            _pack_phases(_V_BLACK, _V_WHITE, _V_WHITE),  # L3 -> ends White
            CLEAR_PHASE_BLACK_FRAMES,
            CLEAR_PHASE_WHITE_FRAMES,
            clear_cycles - 1,                            # SR_AB = cycles - 1
            CLEAR_FINAL_SETTLE_FRAMES,
            0, 0, 0,
        ),
    ])

    # 2) WF_DRAW_ULTRA: Fast stroke appearance + optional in-flight B->B / W->W polish
    draw_cycles = max(1, DRAW_REPEAT_CYCLES)
    wf_draw = _build_lut([
        (
            _pack_phases(_V_HOLD, _V_BLACK if DRAW_INFLIGHT_DARKEN else _V_HOLD),
            _pack_phases(_V_WHITE, _V_WHITE),
            _pack_phases(_V_BLACK, _V_BLACK),
            _pack_phases(_V_HOLD, _V_WHITE if DRAW_INFLIGHT_WHITE else _V_HOLD),
            DRAW_PHASE_A_FRAMES,
            DRAW_PHASE_B_FRAMES,
            draw_cycles - 1,
            0, 0, 0, 0,
        ),
    ])

    # 3) WF_DARKEN_FINISH: Post-stroke darken on L0 (B->B) with optional white hold
    dk_total = max(1, DARKEN_BLACK_FRAMES)
    dk_white = min(max(0, DARKEN_WHITE_HOLD_FRAMES), dk_total)
    dk_pure  = dk_total - dk_white
    wf_darken = _build_lut([
        (
            _pack_phases(_V_BLACK, _V_BLACK),
            _pack_phases(_V_WHITE, _V_WHITE),
            _pack_phases(_V_BLACK, _V_BLACK),
            _pack_phases(_V_HOLD, _V_WHITE if dk_white > 0 else _V_HOLD),
            dk_pure,
            dk_white,
            0, 0, 0, 0, 0,
        ),
    ])

    # 4) WF_ERASE_CLEAN: Pixel-level local deep erase ONLY on L1 (B->W); L3 stays 0V!
    erase_cycles = max(1, ERASE_SHAKE_CYCLES)
    erase_groups = [
        (
            _pack_phases(_V_HOLD, _V_HOLD, _V_HOLD),
            _pack_phases(_V_WHITE, _V_BLACK, _V_WHITE),
            _pack_phases(_V_HOLD, _V_HOLD, _V_BLACK),
            _pack_phases(_V_HOLD, _V_HOLD, _V_HOLD),
            ERASE_PRE_WHITE_FRAMES,
            ERASE_SHAKE_BLACK_FRAMES,
            erase_cycles - 1,
            ERASE_FINAL_WHITE_FRAMES,
            0, 0, 0,
        ),
    ]
    if ERASE_POLISH_TAIL_FRAMES > 0:
        erase_groups.append((
            _pack_phases(_V_BLACK),
            _pack_phases(_V_WHITE),
            _pack_phases(_V_BLACK),
            _pack_phases(_V_WHITE),
            ERASE_POLISH_TAIL_FRAMES,
            0, 0, 0, 0, 0, 0,
        ))
    wf_erase = _build_lut(erase_groups)

    # 5) WF_WHITE_POLISH: Flicker-free post-erase pure white sweep on L3 (W->W)
    polish_groups = [
        (
            _pack_phases(_V_HOLD),
            _pack_phases(_V_WHITE),
            _pack_phases(_V_BLACK),
            _pack_phases(_V_WHITE),
            POLISH_WHITE_FRAMES,
            0, 0, 0, 0, 0, 0,
        ),
    ]
    if POLISH_TAIL_FRAMES > 0:
        polish_groups.append((
            _pack_phases(_V_HOLD),
            _pack_phases(_V_WHITE),
            _pack_phases(_V_BLACK),
            _pack_phases(_V_WHITE),
            POLISH_TAIL_FRAMES,
            0, 0, 0, 0, 0, 0,
        ))
    wf_polish = _build_lut(polish_groups)

    return wf_clear, wf_draw, wf_darken, wf_erase, wf_polish


WF_CLEAR_CUSTOM, WF_DRAW_ULTRA, WF_DARKEN_FINISH, WF_ERASE_CLEAN, WF_WHITE_POLISH = build_all_luts()


# =============================================================================
# Native Viper Helpers (~0.15 ms on Pico 2 W) with Pure-Python Fallbacks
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

    @micropython.viper
    def _zero_buf(buf: ptr8, length: int):
        i = 0
        while i < length:
            buf[i] = 0
            i += 1

    _VIPER_ENABLED = True
except Exception:
    def _transpose_fast(src, dst):
        for page in range(16):
            src_base = page * 296
            dst_idx = 15 - page
            for x in range(296):
                dst[dst_idx] = src[src_base + x]
                dst_idx += 16

    def _zero_buf(buf, length):
        for i in range(length):
            buf[i] = 0

    _VIPER_ENABLED = False


# =============================================================================
# Shared Hardware Interface
# =============================================================================
class HardwareConfig:
    def __init__(self, i2c_addr=TOUCH_I2C_ADDR):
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
# 2.9" e-Paper Driver (Dynamic Tunable 5-LUT Continuous Partial Session)
# =============================================================================
class EPD_2in9_Landscape:
    def __init__(self, hw):
        self.hw = hw
        self.width = LANDSCAPE_WIDTH    # 296
        self.height = LANDSCAPE_HEIGHT  # 128

        self.buffer = bytearray(self.width * self.height // 8)
        self.fb = framebuf.FrameBuffer(
            self.buffer, self.width, self.height, framebuf.MONO_VLSB
        )

        self._phys_buf = bytearray(EPD_PHYS_WIDTH * EPD_PHYS_HEIGHT // 8)
        self._partial_powered = False
        self._active_lut = None

    def is_partial_powered(self):
        return self._partial_powered

    def _transpose_to_phys(self, src):
        _transpose_fast(src, self._phys_buf)
        return self._phys_buf

    def is_busy(self):
        return self.hw.busy_pin.value() == 1

    def wait_busy(self, timeout_ms=5000):
        t0 = utime.ticks_ms()
        while self.hw.busy_pin.value() == 1:
            if utime.ticks_diff(utime.ticks_ms(), t0) > timeout_ms:
                print("WARNING: EPD BUSY timeout!")
                return False
            utime.sleep_ms(2)
        return True

    def reset(self):
        self.hw.reset_pin.value(1)
        utime.sleep_ms(CLEAR_RESET_HOLD_MS)
        self.hw.reset_pin.value(0)
        utime.sleep_ms(CLEAR_RESET_LOW_MS)
        self.hw.reset_pin.value(1)
        utime.sleep_ms(CLEAR_RESET_HOLD_MS)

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

    def _load_lut(self, lut):
        """Hot-swap 153-byte LUT SRAM in < 1 ms without resetting the panel."""
        if self._active_lut is lut:
            return
        self.send_command(0x32)
        self.send_data_buf(lut)
        self.wait_busy()
        self._active_lut = lut

    def _load_lut_with_voltages(self, lut):
        """Load custom LUT + driving voltages for Display Mode 1 (0xC7)."""
        self._active_lut = None
        self._load_lut(lut)
        self.send_command(0x3F)
        self.send_data(EPD_V_EOPT)
        self.send_command(0x03)
        self.send_data(EPD_V_VGH)
        self.send_command(0x04)
        self.send_data(EPD_V_VSH1)
        self.send_data(EPD_V_VSH2)
        self.send_data(EPD_V_VSL)
        self.send_command(0x2C)
        self.send_data(EPD_V_VCOM)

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
        """
        Full refresh (blocking). Writes both 0x24 and 0x26 RAM to sync Ping-Pong.
        Honors CLEAR_USE_OTP and CLEAR_PASS_COUNT.
        """
        if image is None:
            image = self.buffer
        phys = self._transpose_to_phys(image)

        self.set_cursor(0, 0)
        self.send_command(0x24)  # Write New RAM
        self.send_data_buf(phys)

        self.set_cursor(0, 0)
        self.send_command(0x26)  # Write Old RAM
        self.send_data_buf(phys)

        passes = max(1, CLEAR_PASS_COUNT)
        t0 = utime.ticks_ms()
        if CLEAR_USE_OTP:
            for _ in range(passes):
                self.send_command(0x22)
                self.send_data(0xF7)
                self.send_command(0x20)
                self.wait_busy()
        else:
            self._load_lut_with_voltages(WF_CLEAR_CUSTOM)
            for _ in range(passes):
                self.send_command(0x22)
                self.send_data(0xC7)  # Use custom 0x32 LUT in Display Mode 1
                self.send_command(0x20)
                self.wait_busy()
        elapsed = utime.ticks_diff(utime.ticks_ms(), t0)
        print("Clear [{} x{}]: {} ms".format("OTP" if CLEAR_USE_OTP else "CUSTOM", passes, elapsed))

        self._partial_powered = False
        self._active_lut = None

    def _begin_partial_session(self, lut):
        self.hw.reset_pin.value(0)
        utime.sleep_us(200)
        self.hw.reset_pin.value(1)

        self._active_lut = None
        self._load_lut(lut)

        self.send_command(0x37)
        self.send_data_buf(PARTIAL_OPT_37)

        self.send_command(0x3C)
        self.send_data(0x80)

        self.send_command(0x22)
        self.send_data(0xC0)
        self.send_command(0x20)
        self.wait_busy()

        self.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
        self._partial_powered = True

    def end_partial_session(self):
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
# Handwriting Application (Per-Pixel Trail Ring Buffer + Tunable Multi-Pass)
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

        # Pre-allocated Per-Pixel Trail Storage (~94 KB total, zero GC churn)
        self.trail_ref = bytearray(LANDSCAPE_WIDTH * LANDSCAPE_HEIGHT)
        self._tx = array("H", (0 for _ in range(TRAIL_CAP)))  # uint16 X: 0..295
        self._ty = bytearray(TRAIL_CAP)                       # uint8  Y: 0..127
        self._tt = array("I", (0 for _ in range(TRAIL_CAP)))  # uint32 ticks_ms
        self._q_head = 0
        self._q_tail = 0
        self._q_count = 0

        self.mode = MODE_DRAW
        self.dirty = False
        self._erase_passes_left  = 0
        self._polish_passes_left = 0
        self._darken_passes_left = 0

        self.last_pt = None
        self.last_touch_ms = 0
        self.last_draw_ms = 0
        self.last_refresh_ms = 0
        self._refresh_start_ms = None
        self._refresh_tag = ""
        self._frame_count = 0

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

    def _trail_stamp_pixel(self, px, py, ts):
        if self._q_count >= TRAIL_CAP:
            self._trail_pop_oldest()

        tail = self._q_tail
        self._tx[tail] = px
        self._ty[tail] = py
        self._tt[tail] = ts
        self._q_tail = (tail + 1) & TRAIL_MASK
        self._q_count += 1

        ref = self.trail_ref
        ebuf = self.epd.buffer
        for dy in range(BRUSH_SIZE):
            yy = py + dy
            row_off = yy * 296
            byte_row = (yy >> 3) * 296
            inv_mask = ~(1 << (yy & 7)) & 0xFF
            for dx in range(BRUSH_SIZE):
                xx = px + dx
                r_idx = row_off + xx
                c = ref[r_idx]
                if c < 255:
                    ref[r_idx] = c + 1
                ebuf[byte_row + xx] &= inv_mask

    def _trail_pop_oldest(self):
        head = self._q_head
        px = self._tx[head]
        py = self._ty[head]
        self._q_head = (head + 1) & TRAIL_MASK
        self._q_count -= 1

        ref = self.trail_ref
        ebuf = self.epd.buffer
        sbuf = self.static_buf
        for dy in range(BRUSH_SIZE):
            yy = py + dy
            row_off = yy * 296
            byte_row = (yy >> 3) * 296
            bit_mask = 1 << (yy & 7)
            for dx in range(BRUSH_SIZE):
                xx = px + dx
                r_idx = row_off + xx
                c = ref[r_idx]
                if c > 0:
                    c -= 1
                    ref[r_idx] = c
                    if c == 0:
                        b_idx = byte_row + xx
                        if sbuf[b_idx] & bit_mask:
                            ebuf[b_idx] |= bit_mask

    def _trail_add_stroke(self, x0, y0, x1, y1, t0, t1):
        max_x = LANDSCAPE_WIDTH - BRUSH_SIZE
        min_y = TOOLBAR_HEIGHT
        max_y = LANDSCAPE_HEIGHT - BRUSH_SIZE

        x0 = min(max(x0, 0), max_x)
        x1 = min(max(x1, 0), max_x)
        y0 = min(max(y0, min_y), max_y)
        y1 = min(max(y1, min_y), max_y)

        dx = x1 - x0
        dy = y1 - y0
        adx = dx if dx >= 0 else -dx
        ady = dy if dy >= 0 else -dy
        steps = adx if adx >= ady else ady

        if steps == 0:
            self._trail_stamp_pixel(x1, y1, t1)
            return

        dt = utime.ticks_diff(t1, t0)
        if dt < 0:
            dt = 0
        elif dt > 60:
            dt = 60
        base_t = utime.ticks_add(t1, -dt)

        for i in range(1, steps + 1):
            px = x0 + (dx * i) // steps
            py = y0 + (dy * i) // steps
            pt = utime.ticks_add(base_t, (dt * i) // steps)
            self._trail_stamp_pixel(px, py, pt)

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

        trail_label = "K2:TRL {:.1f}s".format(TRAIL_TTL_MS / 1000.0)
        if self.mode == MODE_TRAIL:
            fb.fill_rect(136, 1, 96, 13, COLOR_BLACK)
            fb.text(trail_label, 140, 4, COLOR_WHITE)
        else:
            fb.rect(136, 1, 96, 13, COLOR_BLACK)
            fb.text(trail_label, 140, 4, COLOR_BLACK)

        fb.text("PX-HD", 252, 4, COLOR_BLACK)

    def clear_all(self, wait_prev=True):
        """KEY0: Wipe permanent strokes + per-pixel trail and run tunable full clear."""
        print("KEY0 -> Clear screen")
        self._blink_led(1)
        self._q_head = 0
        self._q_tail = 0
        self._q_count = 0
        _zero_buf(self.trail_ref, len(self.trail_ref))
        self.last_pt = None
        self._erase_passes_left  = 0
        self._polish_passes_left = 0
        self._darken_passes_left = 0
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
        self._darken_passes_left = 0
        mode_name = "DRAW" if new_mode == MODE_DRAW else "TRAIL ({:.1f}s)".format(TRAIL_TTL_MS / 1000.0)
        print("Mode switched ->", mode_name)
        self._draw_toolbar(self.epd.fb)
        self._erase_passes_left = max(1, ERASE_PASS_COUNT)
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
        prev_ms = self.last_touch_ms
        self.last_touch_ms = now_ms

        if event_id == 4:
            self.last_pt = None
            return

        if y < TOOLBAR_HEIGHT:
            self.last_pt = None
            return

        is_new_stroke = (event_id == 1 or self.last_pt is None)
        if is_new_stroke:
            x0, y0 = x, y
        else:
            x0, y0 = self.last_pt
            if x0 == x and y0 == y:
                return
            if abs(x - x0) + abs(y - y0) > MAX_STEP_DIST:
                x0, y0 = x, y
                is_new_stroke = True

        self.last_pt = (x, y)
        self.last_draw_ms = now_ms

        if self.mode == MODE_DRAW:
            self._draw_thick_line(self.static_fb, x0, y0, x, y, COLOR_BLACK, BRUSH_SIZE)
            self._draw_thick_line(self.epd.fb, x0, y0, x, y, COLOR_BLACK, BRUSH_SIZE)
            self.dirty = True
            if DARKEN_ENABLE and DARKEN_PASS_COUNT > 0:
                self._darken_passes_left = DARKEN_PASS_COUNT
        else:
            t0 = now_ms if is_new_stroke else prev_ms
            self._trail_add_stroke(x0, y0, x, y, t0, now_ms)
            self.dirty = True

    def _update_trail_expiry(self, now_ms):
        expired = 0
        tt = self._tt
        while self._q_count > 0:
            if utime.ticks_diff(now_ms, tt[self._q_head]) >= TRAIL_TTL_MS:
                self._trail_pop_oldest()
                expired += 1
            else:
                break
        if expired > 0:
            self.dirty = True
            self._erase_passes_left = max(1, ERASE_PASS_COUNT)

    def _trigger_partial(self, now_ms, lut, tag):
        if self.epd.display_partial_async(self.epd.buffer, lut=lut):
            self.last_refresh_ms = now_ms
            self._refresh_start_ms = now_ms
            self._refresh_tag = tag
            return True
        return False

    def _queue_polish_after_erase(self):
        if self._erase_passes_left == 0 and POLISH_ENABLE and POLISH_PASS_COUNT > 0:
            self._polish_passes_left = POLISH_PASS_COUNT

    def run(self):
        utime.sleep_ms(100)
        print("1/3 Init e-Paper (296x128, Viper={}, SPI={}MHz, FR={}, Ring={})...".format(
            _VIPER_ENABLED, SPI_BAUDRATE // 1_000_000, LUT_FRAME_RATE, TRAIL_CAP
        ))
        self.clear_all(wait_prev=False)
        print("2/3 Init ICNT86 Touch...")
        self.tp.init()
        print("3/3 Ready! KEY0=Clear | KEY1=Draw | KEY2=Per-Pixel Trail")

        while True:
            now_ms = utime.ticks_ms()

            # 1. Check physical buttons (KEY0 / KEY1 / KEY2)
            self._poll_keys(now_ms)

            # 2. Sample capacitive touch continuously (even while panel is refreshing)
            self._poll_touch(now_ms)

            # 3. Expire individual trail pixels whose exact timestamp reached TRAIL_TTL_MS
            self._update_trail_expiry(now_ms)

            # 4. Dynamic tunable multi-pass partial refresh scheduler
            if not self.epd.is_busy():
                if self._refresh_start_ms is not None:
                    elapsed = utime.ticks_diff(now_ms, self._refresh_start_ms)
                    self._refresh_start_ms = None
                    self._frame_count += 1
                    if self._frame_count <= 5 or self._frame_count % 15 == 0 or self._refresh_tag != "DRAW":
                        print("Partial [{}] #{}: {} ms".format(self._refresh_tag, self._frame_count, elapsed))

                if self.dirty:
                    if self._erase_passes_left > 0:
                        if self._trigger_partial(now_ms, WF_ERASE_CLEAN, "ERASE"):
                            self.dirty = False
                            self._erase_passes_left -= 1
                            self._queue_polish_after_erase()
                    else:
                        if self._trigger_partial(now_ms, WF_DRAW_ULTRA, "DRAW"):
                            self.dirty = False
                elif self._erase_passes_left > 0:
                    if self._trigger_partial(now_ms, WF_ERASE_CLEAN, "ERASE"):
                        self._erase_passes_left -= 1
                        self._queue_polish_after_erase()
                elif self._polish_passes_left > 0:
                    if self._trigger_partial(now_ms, WF_WHITE_POLISH, "POLISH"):
                        self._polish_passes_left -= 1
                elif self._darken_passes_left > 0 and self.last_pt is None:
                    if utime.ticks_diff(now_ms, self.last_draw_ms) >= DARKEN_DELAY_MS:
                        if self._trigger_partial(now_ms, WF_DARKEN_FINISH, "DARKEN"):
                            self._darken_passes_left -= 1
                elif self.epd.is_partial_powered():
                    if utime.ticks_diff(now_ms, self.last_refresh_ms) >= IDLE_POWERDOWN_MS:
                        self.epd.end_partial_session()

            utime.sleep_ms(1)


if __name__ == "__main__":
    app = HandwritingApp()
    app.run()
