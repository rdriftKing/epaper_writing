# *****************************************************************************
# * | File        : Pico_ePaper_Handwriting.py
# * | Target      : Raspberry Pi Pico / Pico 2 W + Waveshare 2.9" CapTouch e-Paper
# * | Orientation : Landscape (296 x 128)
# * | Engine      : Method 2 — Full-Screen Per-Pixel Pipeline (Dual-RAM 0x24/0x26)
# * | Controls    :
# * |   KEY0 (GP2)  -> Clear screen (Full refresh with tunable phases & cycles)
# * |   KEY1 (GP3)  -> Normal Handwriting Mode (25 FPS pipeline + exact pulse cap)
# * |   KEY2 (GP15) -> Per-Pixel Trail Mode (Simultaneous draw & 3-phase local erase)
# *****************************************************************************

from machine import Pin, SPI, I2C
from array import array
import framebuf
import gc
import utime

# =============================================================================
# ★★★ 驅動與手寫參數集中調校區（所有時間、幀數、次數上限皆在此統一修改）★★★
# 備註：SSD1680 在預設幀率 LUT_FRAME_RATE = 2 下，每 1 幀 (frame) ≈ 24 ms
#       流水線每 1 拍 (tick) ≈ (PIPE_TICK_FRAMES × 24 ms) + ~18 ms 固定與雙 RAM SPI 開銷
#       → PIPE_TICK_FRAMES = 1 時，每拍約 40~45 ms（~22~25 FPS）！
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

# --- [3] 方法 2 逐像素流水線核心參數（KEY1 手寫出現 & 次數上限）---
PIPE_TICK_FRAMES          = 1           # 流水線每 1 拍打幾幀 (1 ≈ 42 ms/拍 ≈ 24 FPS；2 ≈ 66 ms/拍)
PIPE_DRAW_MAX_STEPS       = 6           # 每個黑筆跡像素「精準刷新次數上限」(1~63 拍)
                                        #   → 剛畫下 1~2 拍 (45~90 ms) 就浮出，接著自動補強到滿 6 拍
                                        #   → 滿 6 拍立刻鎖定 0 V 停火，絕不過曝變粗！
                                        #   → 抬筆後最後一筆也會自動跑滿 6 拍再停，不會偏淡！
PIPE_IDLE_WHITE_PULSE     = True        # True=每拍維持白底 L3 抗 VCOM 偏壓（防止空白處變黑）；False=0V

# --- [4] KEY2 TRAIL 拖曳模式與逐像素局部清除參數（與手寫並行同一條流水線！）---
TRAIL_TTL_MS              = 2000        # 筆跡存活時間，超過即逐像素進入清除流水線 (ms)
TRAIL_CAP                 = 16384       # 逐像素時間戳環狀佇列容量 (須為 2 的次方，16384 約 112 KB)
                                        #   註：像素狀態表 pix_state (37 KB) 與交叉計數表 trail_ref (37 KB)
                                        #   皆已涵蓋 100% 整張畫面 (296x128 = 37,888 像素)，永不會爆！

# 單一過期像素的 3 階段局部去殘影清除拍數（每拍長度 = PIPE_TICK_FRAMES 幀）
PIPE_ERASE_PRE_WHITE      = 1           # 清除階段 1：預洗白拍數 (0~31 拍)
PIPE_ERASE_SHAKE_BLACK    = 2           # 清除階段 2：反向拉黑搖鬆粒子拍數 (0~31 拍，0=不搖鬆)
PIPE_ERASE_FINAL_WHITE    = 12          # 清除階段 3：強白徹底清除拍數 (1~63 拍，滿了自動鎖定 0 V)
                                        #   → 只有過期像素執行 1W→2B→12W，周圍白底與其他筆跡 0 V 不閃！

# --- [5] SSD1680 自訂 LUT 類比驅動電壓（對應 0x3F, 0x03, 0x04, 0x2C）---
EPD_V_EOPT                = 0x22
EPD_V_VGH                 = 0x17
EPD_V_VSH1                = 0x41
EPD_V_VSH2                = 0xB0
EPD_V_VSL                 = 0x32
EPD_V_VCOM                = 0x36

# =============================================================================
# 固定硬體常數、腳位與逐像素狀態編碼
# =============================================================================
EPD_PHYS_WIDTH    = 128
EPD_PHYS_HEIGHT   = 296
TOTAL_PIXELS      = LANDSCAPE_WIDTH * LANDSCAPE_HEIGHT  # 37,888 pixels (100% of screen)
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

# Display option bytes for command 0x37 (proven Waveshare Mode 2 config;
# fire_pipeline_tick_async explicitly writes both 0x26 and 0x24 before every 0x20)
PARTIAL_OPT_37 = bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00])

# Per-pixel 1-byte state machine encoding in pix_state[y_phys * 128 + x_phys]:
#   0          : ST_IDLE_WHITE      -> (Old=1, New=1) = L3 (0 V Hold)
#   1 .. 63    : ST_ERASE_FIN_W     -> (Old=0, New=1) = L1 (White), counts down to 0
#   65 .. 95   : ST_ERASE_PRE_W     -> (Old=0, New=1) = L1 (White), counts down to 64 -> SHAKE_B / FIN_W
#   97 .. 127  : ST_ERASE_SHAKE_B   -> (Old=1, New=0) = L2 (Black), counts down to 96 -> FIN_W
#   128        : ST_IDLE_BLACK      -> (Old=0, New=0) = L0 (0 V Hold)
#   129 .. 191 : ST_DRAW            -> (Old=1, New=0) = L2 (Black), counts down to 128
ST_IDLE_WHITE      = 0
ST_ERASE_PRE_BASE  = 64
ST_ERASE_SHK_BASE  = 96
ST_IDLE_BLACK      = 128
ST_DRAW_BASE       = 128


# =============================================================================
# SSD1680 LUT 動態建構器
# =============================================================================
_V_HOLD  = 0  # 00: 0 V (不驅動)
_V_BLACK = 1  # 01: VSH1 (拉黑)
_V_WHITE = 2  # 10: VSL  (拉白)


def _pack_phases(pa=0, pb=0, pc=0, pd=0):
    return ((pa & 3) << 6) | ((pb & 3) << 4) | ((pc & 3) << 2) | (pd & 3)


def _build_lut(groups, frame_rate=None):
    """
    Build a 153-byte SSD1680 LUT for command 0x32.
    Group tuple: (l0, l1, l2, l3, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp)
    Timing bytes per group: [TP_A, TP_B, SR_AB, TP_C, TP_D, SR_CD, RP]
    """
    if frame_rate is None:
        frame_rate = LUT_FRAME_RATE
    lut = bytearray(153)
    for g_idx, g in enumerate(groups):
        l0, l1, l2, l3, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp = g
        lut[0  + g_idx] = l0 & 0xFF
        lut[12 + g_idx] = l1 & 0xFF
        lut[24 + g_idx] = l2 & 0xFF
        lut[36 + g_idx] = l3 & 0xFF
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
    """Build both the custom KEY0 clear LUT and the 1-tick per-pixel pipeline LUT."""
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
            clear_cycles - 1,
            CLEAR_FINAL_SETTLE_FRAMES,
            0, 0, 0,
        ),
    ])

    # 2) WF_PIPELINE_TICK: Single-tick per-pixel LUT
    #    - L0 (0->0 settled black) : 0 V HOLD (never over-drives!)
    #    - L1 (0->1 erase white)   : WHITE for PIPE_TICK_FRAMES
    #    - L2 (1->0 draw/shake blk): BLACK for PIPE_TICK_FRAMES
    #    - L3 (1->1 settled white) : 0 V HOLD (zero background flicker!)
    tick_frames = max(1, PIPE_TICK_FRAMES)
    wf_pipe = _build_lut([
        (
            _pack_phases(_V_HOLD),
            _pack_phases(_V_WHITE),
            _pack_phases(_V_BLACK),
            _pack_phases(_V_WHITE if PIPE_IDLE_WHITE_PULSE else _V_HOLD),
            tick_frames,
            0, 0, 0, 0, 0, 0,
        ),
    ])
    return wf_clear, wf_pipe


WF_CLEAR_CUSTOM, WF_PIPELINE_TICK = build_all_luts()


def _clamped_draw_state():
    steps = min(max(1, PIPE_DRAW_MAX_STEPS), 63)
    return ST_DRAW_BASE + steps


def _clamped_erase_params():
    pre_w = min(max(0, PIPE_ERASE_PRE_WHITE), 31)
    shk_b = min(max(0, PIPE_ERASE_SHAKE_BLACK), 31)
    fin_w = min(max(0, PIPE_ERASE_FINAL_WHITE), 63)
    return pre_w, shk_b, fin_w


def _initial_erase_state():
    pre_w, shk_b, fin_w = _clamped_erase_params()
    if pre_w > 0:
        return ST_ERASE_PRE_BASE + pre_w
    if shk_b > 0:
        return ST_ERASE_SHK_BASE + shk_b
    if fin_w > 0:
        return fin_w
    return ST_IDLE_WHITE


# =============================================================================
# Native Viper Pipeline Engine (~0.2 - 1.2 ms on Pico 2 W) + Python Fallbacks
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
    def _fill_buf(buf: ptr8, length: int, val: int):
        i = 0
        while i < length:
            buf[i] = val
            i += 1

    @micropython.viper
    def _pipeline_step_fast(
        pix_state: ptr8,
        row_active: ptr8,
        old_buf: ptr8,
        new_buf: ptr8,
        shk_b: int,
        fin_w: int,
    ) -> int:
        """
        Advance the full-screen per-pixel state machine by 1 pipeline tick.
        - row_active[y] == 0: row completely settled -> skipped in 1 cycle!
        - row_active[y] == 1: row just finished on prior tick -> write settled
                              (0,0)/(1,1) into old/new buffers and clear to 0.
        - row_active[y] == 2: row has actively driving pixels -> emit (old, new)
                              pulses, decrement counters, and mark next row state.
        Returns number of rows that have driving pixels in THIS tick (>0 => trigger 0x20).
        """
        driving_rows = 0
        y = 0
        while y < 296:
            ra = row_active[y]
            if ra != 0:
                row_pix = y << 7      # y * 128
                row_byt = y << 4      # y * 16
                row_had_drive = 0
                row_still_drive = 0

                xb = 0
                while xb < 16:
                    old_b = 0
                    new_b = 0
                    base_p = row_pix + (xb << 3)
                    bit = 0
                    while bit < 8:
                        old_b <<= 1
                        new_b <<= 1
                        p = base_p + bit
                        st = pix_state[p]
                        if st == 0:
                            # ST_IDLE_WHITE -> (1, 1) L3=0V
                            old_b |= 1
                            new_b |= 1
                        elif st == 128:
                            # ST_IDLE_BLACK -> (0, 0) L0=0V
                            pass
                        elif st > 128:
                            # ST_DRAW -> (1, 0) L2=BLACK
                            old_b |= 1
                            row_had_drive = 1
                            nst = st - 1
                            pix_state[p] = nst
                            if nst > 128:
                                row_still_drive = 1
                        elif st > 96:
                            # ST_ERASE_SHAKE_B -> (1, 0) L2=BLACK
                            old_b |= 1
                            row_had_drive = 1
                            nst = st - 1
                            if nst == 96:
                                nst = fin_w
                            pix_state[p] = nst
                            if nst != 0:
                                row_still_drive = 1
                        elif st > 64:
                            # ST_ERASE_PRE_W -> (0, 1) L1=WHITE
                            new_b |= 1
                            row_had_drive = 1
                            nst = st - 1
                            if nst == 64:
                                if shk_b > 0:
                                    nst = 96 + shk_b
                                else:
                                    nst = fin_w
                            pix_state[p] = nst
                            if nst != 0:
                                row_still_drive = 1
                        else:
                            # 1..63: ST_ERASE_FIN_W -> (0, 1) L1=WHITE
                            new_b |= 1
                            row_had_drive = 1
                            nst = st - 1
                            pix_state[p] = nst
                            if nst != 0:
                                row_still_drive = 1
                        bit += 1

                    old_buf[row_byt + xb] = old_b
                    new_buf[row_byt + xb] = new_b
                    xb += 1

                if row_had_drive != 0:
                    driving_rows += 1
                if row_still_drive != 0:
                    row_active[y] = 2
                elif row_had_drive != 0:
                    # Needs 1 cleanup rewrite on next tick so old/new become settled 0V
                    row_active[y] = 1
                else:
                    row_active[y] = 0
            y += 1
        return driving_rows

    _VIPER_ENABLED = True
except Exception:
    def _transpose_fast(src, dst):
        for page in range(16):
            src_base = page * 296
            dst_idx = 15 - page
            for x in range(296):
                dst[dst_idx] = src[src_base + x]
                dst_idx += 16

    def _fill_buf(buf, length, val):
        for i in range(length):
            buf[i] = val

    def _pipeline_step_fast(pix_state, row_active, old_buf, new_buf, shk_b, fin_w):
        driving_rows = 0
        for y in range(296):
            ra = row_active[y]
            if ra == 0:
                continue
            row_pix = y << 7
            row_byt = y << 4
            row_had_drive = 0
            row_still_drive = 0
            for xb in range(16):
                old_b = 0
                new_b = 0
                base_p = row_pix + (xb << 3)
                for bit in range(8):
                    old_b <<= 1
                    new_b <<= 1
                    p = base_p + bit
                    st = pix_state[p]
                    if st == 0:
                        old_b |= 1
                        new_b |= 1
                    elif st == 128:
                        pass
                    elif st > 128:
                        old_b |= 1
                        row_had_drive = 1
                        nst = st - 1
                        pix_state[p] = nst
                        if nst > 128:
                            row_still_drive = 1
                    elif st > 96:
                        old_b |= 1
                        row_had_drive = 1
                        nst = st - 1
                        if nst == 96:
                            nst = fin_w
                        pix_state[p] = nst
                        if nst != 0:
                            row_still_drive = 1
                    elif st > 64:
                        new_b |= 1
                        row_had_drive = 1
                        nst = st - 1
                        if nst == 64:
                            nst = (96 + shk_b) if shk_b > 0 else fin_w
                        pix_state[p] = nst
                        if nst != 0:
                            row_still_drive = 1
                    else:
                        new_b |= 1
                        row_had_drive = 1
                        nst = st - 1
                        pix_state[p] = nst
                        if nst != 0:
                            row_still_drive = 1
                old_buf[row_byt + xb] = old_b
                new_buf[row_byt + xb] = new_b
            if row_had_drive:
                driving_rows += 1
            if row_still_drive:
                row_active[y] = 2
            elif row_had_drive:
                row_active[y] = 1
            else:
                row_active[y] = 0
        return driving_rows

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
# 2.9" e-Paper Driver (Dual-RAM 0x24 + 0x26 Pipeline Driver)
# =============================================================================
class EPD_2in9_Pipeline:
    def __init__(self, hw):
        self.hw = hw
        self.width = LANDSCAPE_WIDTH
        self.height = LANDSCAPE_HEIGHT

        # Dual physical buffers (128x296 MONO_HLSB = 4,736 bytes each)
        self.old_phys = bytearray(EPD_PHYS_WIDTH * EPD_PHYS_HEIGHT // 8)
        self.new_phys = bytearray(EPD_PHYS_WIDTH * EPD_PHYS_HEIGHT // 8)

        self._partial_powered = False

    def is_partial_powered(self):
        return self._partial_powered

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

    def _load_lut_with_voltages(self, lut):
        self.send_command(0x32)
        self.send_data_buf(lut)
        self.wait_busy()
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

    def display_base_landscape(self, land_buf):
        """Full refresh (blocking). Transposes land_buf into BOTH old_phys and new_phys."""
        _transpose_fast(land_buf, self.new_phys)
        self.old_phys[:] = self.new_phys

        self.set_cursor(0, 0)
        self.send_command(0x24)  # New RAM
        self.send_data_buf(self.new_phys)

        self.set_cursor(0, 0)
        self.send_command(0x26)  # Old RAM
        self.send_data_buf(self.old_phys)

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
                self.send_data(0xC7)
                self.send_command(0x20)
                self.wait_busy()
        elapsed = utime.ticks_diff(utime.ticks_ms(), t0)
        print("Clear [{} x{}]: {} ms".format("OTP" if CLEAR_USE_OTP else "CUSTOM", passes, elapsed))
        self._partial_powered = False

    def _begin_pipeline_session(self):
        self.hw.reset_pin.value(0)
        utime.sleep_us(200)
        self.hw.reset_pin.value(1)

        # Load only 0x32 LUT (keep panel's factory OTP VCOM/voltages like Waveshare partial!)
        self.send_command(0x32)
        self.send_data_buf(WF_PIPELINE_TICK)
        self.wait_busy()

        self.send_command(0x37)
        self.send_data_buf(PARTIAL_OPT_37)

        self.send_command(0x3C)
        self.send_data(0x80)

        self.send_command(0x22)
        self.send_data(0xC0)     # Clock & Analog ON once for session
        self.send_command(0x20)
        self.wait_busy()

        self.set_window(0, 0, EPD_PHYS_WIDTH - 1, EPD_PHYS_HEIGHT - 1)
        self._partial_powered = True

    def end_pipeline_session(self):
        if not self._partial_powered:
            return
        self.wait_busy()
        self.send_command(0x22)
        self.send_data(0x03)     # Disable Analog + Disable Clock
        self.send_command(0x20)
        self.wait_busy()
        self._partial_powered = False

    def fire_pipeline_tick_async(self):
        """
        Blast BOTH old_phys (0x26) and new_phys (0x24) in ~4.8 ms at 16 MHz SPI
        and trigger one non-blocking Display Mode 2 tick (0x22 0x0C, ~40 ms).
        """
        if self.is_busy():
            return False
        if not self._partial_powered:
            self._begin_pipeline_session()

        self.set_cursor(0, 0, wait=False)
        self.send_command(0x26)  # Old RAM (explicitly controls L0/L1/L2/L3 per pixel!)
        self.send_data_buf(self.old_phys)

        self.set_cursor(0, 0, wait=False)
        self.send_command(0x24)  # New RAM
        self.send_data_buf(self.new_phys)

        self.send_command(0x22)
        self.send_data(0x0C)     # Mode 2 Display ONLY, keep Analog & Clock ON
        self.send_command(0x20)
        return True

    def sleep(self):
        self.end_pipeline_session()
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
# Handwriting Application — Method 2 Full-Screen Per-Pixel Pipeline
# =============================================================================
class HandwritingApp:
    def __init__(self):
        gc.collect()
        self.hw = HardwareConfig()
        self.epd = EPD_2in9_Pipeline(self.hw)
        self.tp = ICNT86_Landscape(self.hw)

        # Logical 296x128 canvas: holds toolbar (y=0..15) + KEY1 permanent ink (y=16..127)
        self.static_buf = bytearray(LANDSCAPE_WIDTH * LANDSCAPE_HEIGHT // 8)
        self.static_fb = framebuf.FrameBuffer(
            self.static_buf, LANDSCAPE_WIDTH, LANDSCAPE_HEIGHT, framebuf.MONO_VLSB
        )

        # --- FULL-SCREEN Per-Pixel Pipeline State (100% of 296x128 = 37,888 px) ---
        # Stored in physical row-major order: index = y_phys * 128 + x_phys
        # where x_phys = 127 - y_land, y_phys = x_land. NEVER overflows!
        self.pix_state  = bytearray(TOTAL_PIXELS)       # 37.0 KB: per-pixel waveform state
        self.row_active = bytearray(EPD_PHYS_HEIGHT)    #  0.3 KB: 0=idle, 1=cleanup, 2=driving

        # --- FULL-SCREEN KEY2 Trail Reference Counter + Ring Queue ---
        # Using range(TRAIL_CAP) gives exact single-shot allocation (no realloc fragmentation)
        self.trail_ref  = bytearray(TOTAL_PIXELS)       # 37.0 KB: crossing-stroke ref count
        self._tx = array("H", range(TRAIL_CAP))         # uint16 X: 0..295 (32 KB for 16384)
        self._ty = bytearray(TRAIL_CAP)                 # uint8  Y: 0..127 (16 KB for 16384)
        self._tt = array("I", range(TRAIL_CAP))         # uint32 ticks_ms  (64 KB for 16384)
        self._q_head = 0
        self._q_tail = 0
        self._q_count = 0

        self.mode = MODE_DRAW
        self._has_work = False

        self.last_pt = None
        self.last_touch_ms = 0
        self.last_tick_ms = 0
        self._tick_start_ms = None
        self._tick_count = 0

        self.prev_keys = [1, 1, 1]
        self.last_key_ms = 0

    def _blink_led(self, state):
        if self.hw.led is not None:
            self.hw.led.value(state)

    def _enqueue_pixel_black(self, x_l, y_l):
        """Start exact PIPE_DRAW_MAX_STEPS black pipeline ONLY if pixel isn't already black."""
        p_idx = (x_l << 7) + (127 - y_l)
        if self.pix_state[p_idx] < ST_IDLE_BLACK:
            self.pix_state[p_idx] = _clamped_draw_state()
            self.row_active[x_l] = 2
            self._has_work = True

    def _enqueue_pixel_white(self, x_l, y_l):
        """Start 3-phase local erase pipeline ONLY if pixel isn't already settled white."""
        p_idx = (x_l << 7) + (127 - y_l)
        st = self.pix_state[p_idx]
        if st >= ST_IDLE_BLACK:
            self.pix_state[p_idx] = _initial_erase_state()
            self.row_active[x_l] = 2
            self._has_work = True

    def _draw_brush_key1(self, px, py):
        """Stamp 2x2 permanent black brush into static_buf & enqueue into black pipeline."""
        sbuf = self.static_buf
        pstate = self.pix_state
        r_act = self.row_active
        draw_st = _clamped_draw_state()
        for dy in range(BRUSH_SIZE):
            yy = py + dy
            byte_row = (yy >> 3) * 296
            inv_mask = ~(1 << (yy & 7)) & 0xFF
            x_p = 127 - yy
            for dx in range(BRUSH_SIZE):
                xx = px + dx
                sbuf[byte_row + xx] &= inv_mask
                p_idx = (xx << 7) + x_p
                # Respect pulse cap: don't re-trigger if pixel is already black/drawing!
                if pstate[p_idx] < ST_IDLE_BLACK:
                    pstate[p_idx] = draw_st
                    r_act[xx] = 2
                    self._has_work = True

    def _draw_line_key1(self, x0, y0, x1, y1):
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
            self._draw_brush_key1(x1, y1)
            return
        for i in range(1, steps + 1):
            self._draw_brush_key1(x0 + (dx * i) // steps, y0 + (dy * i) // steps)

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
        pstate = self.pix_state
        r_act = self.row_active
        draw_st = _clamped_draw_state()
        for dy in range(BRUSH_SIZE):
            yy = py + dy
            row_off = yy * 296
            x_p = 127 - yy
            for dx in range(BRUSH_SIZE):
                xx = px + dx
                r_idx = row_off + xx
                c = ref[r_idx]
                if c < 255:
                    ref[r_idx] = c + 1
                p_idx = (xx << 7) + x_p
                if pstate[p_idx] < ST_IDLE_BLACK:
                    pstate[p_idx] = draw_st
                    r_act[xx] = 2
                    self._has_work = True

    def _trail_pop_oldest(self):
        head = self._q_head
        px = self._tx[head]
        py = self._ty[head]
        self._q_head = (head + 1) & TRAIL_MASK
        self._q_count -= 1

        ref = self.trail_ref
        sbuf = self.static_buf
        pstate = self.pix_state
        r_act = self.row_active
        erase_st = _initial_erase_state()
        for dy in range(BRUSH_SIZE):
            yy = py + dy
            row_off = yy * 296
            byte_row = (yy >> 3) * 296
            bit_mask = 1 << (yy & 7)
            x_p = 127 - yy
            for dx in range(BRUSH_SIZE):
                xx = px + dx
                r_idx = row_off + xx
                c = ref[r_idx]
                if c > 0:
                    c -= 1
                    ref[r_idx] = c
                    if c == 0:
                        # Only erase to white if KEY1 permanent static_buf is white here
                        if sbuf[byte_row + xx] & bit_mask:
                            p_idx = (xx << 7) + x_p
                            if pstate[p_idx] >= ST_IDLE_BLACK:
                                pstate[p_idx] = erase_st
                                r_act[xx] = 2
                                self._has_work = True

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

    def _draw_toolbar_to_static(self):
        fb = self.static_fb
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

        fb.text("PIPE2", 252, 4, COLOR_BLACK)

    def _sync_toolbar_to_pipeline(self):
        """Diff toolbar region (y=0..15) in static_buf against pix_state so mode switches cleanly."""
        sbuf = self.static_buf
        pstate = self.pix_state
        r_act = self.row_active
        draw_st = _clamped_draw_state()
        erase_st = _initial_erase_state()

        for yy in range(TOOLBAR_HEIGHT):
            byte_row = (yy >> 3) * 296
            bit_mask = 1 << (yy & 7)
            x_p = 127 - yy
            for xx in range(LANDSCAPE_WIDTH):
                want_white = (sbuf[byte_row + xx] & bit_mask) != 0
                p_idx = (xx << 7) + x_p
                st = pstate[p_idx]
                if want_white:
                    if st >= ST_IDLE_BLACK:
                        pstate[p_idx] = erase_st
                        r_act[xx] = 2
                        self._has_work = True
                else:
                    if st < ST_IDLE_BLACK:
                        pstate[p_idx] = draw_st
                        r_act[xx] = 2
                        self._has_work = True

    def _sync_full_screen_settled(self):
        """After KEY0 full clear, initialize pix_state to exact settled BLACK/WHITE."""
        _fill_buf(self.pix_state, TOTAL_PIXELS, ST_IDLE_WHITE)
        _fill_buf(self.row_active, EPD_PHYS_HEIGHT, 0)
        sbuf = self.static_buf
        pstate = self.pix_state
        # Only toolbar (y=0..15) contains black pixels right after full clear
        for yy in range(TOOLBAR_HEIGHT):
            byte_row = (yy >> 3) * 296
            bit_mask = 1 << (yy & 7)
            x_p = 127 - yy
            for xx in range(LANDSCAPE_WIDTH):
                if (sbuf[byte_row + xx] & bit_mask) == 0:
                    pstate[(xx << 7) + x_p] = ST_IDLE_BLACK

    def clear_all(self, wait_prev=True):
        """KEY0: Wipe all strokes + pipeline states and run tunable full clear."""
        print("KEY0 -> Clear screen")
        self._blink_led(1)
        self._q_head = 0
        self._q_tail = 0
        self._q_count = 0
        _fill_buf(self.trail_ref, TOTAL_PIXELS, 0)
        self.last_pt = None
        self._has_work = False
        self._tick_start_ms = None

        self.static_fb.fill(COLOR_WHITE)
        self._draw_toolbar_to_static()

        if wait_prev:
            self.epd.end_pipeline_session()
            self.epd.wait_busy()
        self.epd.init()
        self.epd.display_base_landscape(self.static_buf)
        self._sync_full_screen_settled()
        self._blink_led(0)

    def set_mode(self, new_mode):
        if self.mode == new_mode:
            return
        self.mode = new_mode
        self.last_pt = None
        mode_name = "DRAW (Pipeline)" if new_mode == MODE_DRAW else "TRAIL ({:.1f}s Pipeline)".format(TRAIL_TTL_MS / 1000.0)
        print("Mode switched ->", mode_name)
        self._draw_toolbar_to_static()
        self._sync_toolbar_to_pipeline()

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

        if self.mode == MODE_DRAW:
            self._draw_line_key1(x0, y0, x, y)
        else:
            t0 = now_ms if is_new_stroke else prev_ms
            self._trail_add_stroke(x0, y0, x, y, t0, now_ms)

    def _update_trail_expiry(self, now_ms):
        tt = self._tt
        while self._q_count > 0:
            if utime.ticks_diff(now_ms, tt[self._q_head]) >= TRAIL_TTL_MS:
                self._trail_pop_oldest()
            else:
                break

    def run(self):
        utime.sleep_ms(100)
        gc.collect()
        free_kb = gc.mem_free() // 1024 if hasattr(gc, "mem_free") else -1
        print("1/3 Init Method-2 Per-Pixel Pipeline (Viper={}, SPI={}MHz, Tick={}f, Cap={}, FreeRAM={}KB)...".format(
            _VIPER_ENABLED, SPI_BAUDRATE // 1_000_000, PIPE_TICK_FRAMES, PIPE_DRAW_MAX_STEPS, free_kb
        ))
        self.clear_all(wait_prev=False)
        print("2/3 Init ICNT86 Touch...")
        self.tp.init()
        print("3/3 Ready! KEY0=Clear | KEY1=Draw | KEY2=Per-Pixel Trail")

        _, shk_b, fin_w = _clamped_erase_params()

        while True:
            now_ms = utime.ticks_ms()

            # 1. Check physical buttons (KEY0 / KEY1 / KEY2)
            self._poll_keys(now_ms)

            # 2. Sample capacitive touch continuously (even while panel is refreshing)
            self._poll_touch(now_ms)

            # 3. Expire individual trail pixels into the 3-phase local erase pipeline
            self._update_trail_expiry(now_ms)

            # 4. Step the full-screen per-pixel pipeline whenever panel is free
            if not self.epd.is_busy():
                if self._tick_start_ms is not None:
                    elapsed = utime.ticks_diff(now_ms, self._tick_start_ms)
                    self._tick_start_ms = None
                    self._tick_count += 1
                    if self._tick_count <= 5 or self._tick_count % 25 == 0:
                        print("Pipeline tick #{}: {} ms".format(self._tick_count, elapsed))

                if self._has_work:
                    driving_rows = _pipeline_step_fast(
                        self.pix_state,
                        self.row_active,
                        self.epd.old_phys,
                        self.epd.new_phys,
                        shk_b,
                        fin_w,
                    )
                    if driving_rows > 0:
                        if self.epd.fire_pipeline_tick_async():
                            self.last_tick_ms = now_ms
                            self._tick_start_ms = now_ms
                    else:
                        # All pixels on the entire screen have reached settled 0V!
                        self._has_work = False
                elif self.epd.is_partial_powered():
                    if utime.ticks_diff(now_ms, self.last_tick_ms) >= IDLE_POWERDOWN_MS:
                        self.epd.end_pipeline_session()

            utime.sleep_ms(1)


if __name__ == "__main__":
    app = HandwritingApp()
    app.run()
