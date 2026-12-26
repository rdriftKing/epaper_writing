# *****************************************************************************
# * | File        : Pico_ePaper_Handwriting.py
# * | Target      : Raspberry Pi Pico / Pico 2 W + Waveshare 2.9" CapTouch e-Paper
# * | Orientation : Landscape (296 x 128)
# * | Engine      : Method 2 Turbo — SSD1680 175Hz + EOPT=0x07 + Dynamic Partial MUX
# * |               + 30ms Fast Booster + Auto OTP VCOM + Glass Temp Compensation
# * | Controls    :
# * |   KEY0 (GP2)  -> Clear screen (XON All-Gate-On / OTP full refresh)
# * |   KEY1 (GP3)  -> Normal Handwriting Mode (~110-135 FPS pipeline + exact cap)
# * |   KEY2 (GP15) -> Per-Pixel Trail Mode (Simultaneous draw & 3-phase local erase)
# *****************************************************************************

from machine import Pin, SPI, I2C
from array import array
import framebuf
import gc
import utime

# =============================================================================
# ★★★ 驅動與手寫參數集中調校區（所有時間、幀數、次數上限皆在此統一修改）★★★
# 實機基準數據 (SSD1680 Rev 0.14 @ 25°C):
#   FR=0: 15Hz (66.7ms) | FR=1: 25Hz (40.0ms) | FR=2: 50Hz (20.0ms) | FR=3: 75Hz (13.3ms)
#   FR=4: 100Hz(10.0ms) | FR=5: 125Hz(8.0ms)  | FR=6: 150Hz(6.7ms)  | FR=7: 175Hz(5.73ms)
#   EOPT=0x07 消除 40 ms 拍尾空檔 → FR=7 + 局部 MUX 單拍總計僅 ~7.5~10 ms (~100~135 FPS)！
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
SPI_BAUDRATE              = 20_000_000  # SPI 目標頻率 (SSD1680 上限 20 MHz，Pico 2 W 實分頻 12 MHz)
I2C_FREQ                  = 100_000     # 觸控晶片 I2C 頻率 (Hz)
LUT_FRAME_RATE            = 7           # 流水線波形幀率代碼 (0..7；7=175 Hz=5.73 ms/幀，4=100 Hz)
CLEAR_FRAME_RATE          = 2           # KEY0 全清波形幀率代碼 (2=50 Hz=20 ms/幀)

# --- [2] SSD1680 進階硬體加速與面板保護開關（全數經實機驗證，嚴守安全 ±15 V）---
PIPE_USE_EOPT_KEEP        = True        # True=活躍期間啟用 0x3F=0x07 (砍掉 40 ms 空檔，提速 8 倍！)
                                        #      筆跡停筆時自動補 1 拍 0x3F=0x22 正常放電防回彈變淡
PIPE_PARTIAL_MUX_ENABLE   = True        # True=動態局部 Gate 掃描 (0x01+0x0F+0x45，最少 16 行)
                                        #      大幅縮減 SPI 傳輸且非掃描區 Gate 關閉 (-20 V) 杜絕變灰
EPD_FAST_BOOSTER_0C       = True        # True=啟用 0x0C D=0x00 (30 ms 喚醒，較 POR 90 ms 快 60 ms)
EPD_AUTO_OTP_VCOM         = True        # True=開機從 0x2D 自動讀取本片面板出廠 OTP VCOM (實測 0x38)
TEMP_COMP_ENABLE          = True        # True=讀取 0x1B 玻璃溫度，依室溫自動微調顯影/清除拍數
TEMP_COMP_REF_C           = 25.0        # 溫度補償基準室溫 (°C，低於此溫微幅增加拍數)
TEMP_COMP_SLOPE_PER_C     = 0.02        # 每差 1 °C 的拍數補償斜率 (0.02 = 每降 10 °C +20% 拍數)

# --- [3] KEY0 CLEAR 全刷清除參數（各動作階段時間與次數）---
CLEAR_USE_OTP             = False       # True=改用晶片內建 OTP 全刷 (~3.8s)；False=自訂加速全清
CLEAR_USE_XON             = True        # True=全清黑↔白震盪階段啟用 XON 全閘同步導通 (免捲簾閃爍)
CLEAR_USE_AC_VCOM         = False       # True=全清啟用 L4 AC-VCOM (搭 0x2B 防毛刺)；False=安全 DC-VCOM
CLEAR_RESET_HOLD_MS       = 25          # 硬體 Reset 前後穩定等待時間 (ms)
CLEAR_RESET_LOW_MS        = 2           # 硬體 Reset 低電位脈衝時間 (ms)
CLEAR_PHASE_BLACK_FRAMES  = 12          # 階段 A：全畫面拉黑時間 (幀數 @ CLEAR_FRAME_RATE=2 ≈ 240 ms)
CLEAR_PHASE_WHITE_FRAMES  = 12          # 階段 B：全畫面拉白時間 (幀數 @ CLEAR_FRAME_RATE=2 ≈ 240 ms)
CLEAR_FLASH_CYCLES        = 2           # (全黑→全白) 震盪清洗次數 (次，對應 SR_AB = 次數 - 1)
CLEAR_FINAL_SETTLE_FRAMES = 10          # 階段 C：最終定型時間 (幀數，把文字定黑/背景定白)
CLEAR_PASS_COUNT          = 1           # 按一次 KEY0 重複執行幾次完整清除 (次)

# --- [4] 方法 2 逐像素流水線核心參數（KEY1 手寫出現 & 次數上限）---
# 註：FR=7 (5.73 ms/幀) 下，40 拍 ≈ 229 ms 總顯影劑量（下筆 ~35 ms 即浮出）
PIPE_TICK_FRAMES          = 1           # 流水線每 1 拍打幾幀 (FR=7 時 1 幀 = 5.73 ms)
PIPE_DRAW_MAX_STEPS       = 40          # 每個黑筆跡像素「精準刷新次數上限」(1~127 拍)
PIPE_IDLE_WHITE_PULSE     = False       # False=一般拍 L0/L3 皆維持 0 V（杜絕 -15 V 串擾讓外框與黑塊變淡！）
PIPE_BALANCE_INTERVAL     = 20          # 每隔幾拍插 1 拍「黑+白對稱補電 + 0 V 收尾」維護拍 (0=僅停筆時補)
                                        #   → 仿 Waveshare Group1 (L0=黑/L3=白) 僅 ~3.5% 占空比，
                                        #     既讓白底 100% 純白，又保護外框與既有黑字絕不變淡！
PIPE_SETTLE_BALANCE       = True        # True=停筆放電前補 1 幀對稱維護 (L0=黑/L3=白 → 0 V + EOPT=0x22)

# --- [5] KEY2 TRAIL 拖曳模式與逐像素局部清除參數（與手寫並行同一條流水線！）---
TRAIL_TTL_MS              = 2000        # 筆跡存活時間，超過即逐像素進入清除流水線 (ms)
TRAIL_CAP                 = 16384       # 逐像素時間戳環狀佇列容量 (須為 2 的次方，16384 約 112 KB)

# 單一過期像素的 3 階段局部去殘影清除拍數（FR=7 @ 5.73 ms/幀 對應物理時間：23ms→40ms→252ms）
PIPE_ERASE_PRE_WHITE      = 4           # 清除階段 1：預洗白拍數 (0~31 拍)
PIPE_ERASE_SHAKE_BLACK    = 7           # 清除階段 2：反向拉黑搖鬆粒子拍數 (0~31 拍，0=不搖鬆)
PIPE_ERASE_FINAL_WHITE    = 44          # 清除階段 3：強白徹底清除拍數 (1~63 拍，滿了自動鎖定 0 V)

# --- [6] SSD1680 安全額定類比驅動電壓（嚴守 ±15.0 V，絕不超驅）---
EPD_V_EOPT_NORMAL         = 0x22        # 正常拍尾放電
EPD_V_EOPT_KEEP           = 0x07        # 連續流水線保持 Source 電位 (省下 40 ms/拍)
EPD_V_VGH                 = 0x17        # Gate +20.0 V
EPD_V_VSH1                = 0x41        # Source +15.0 V (標準額定)
EPD_V_VSH2                = 0xA8        # Source2 +5.0 V (POR 保留，未來灰階漸淡用)
EPD_V_VSL                 = 0x32        # Source -15.0 V (標準額定)
EPD_V_VCOM                = 0x38        # VCOM -1.40 V (合規 0x04 格點；本面板實測出廠 OTP 值)

# =============================================================================
# 固定硬體常數、腳位與逐像素狀態編碼
# =============================================================================
EPD_PHYS_WIDTH    = 128
EPD_PHYS_HEIGHT   = 296
ROW_BYTES         = EPD_PHYS_WIDTH // 8                 # 16 bytes / physical row
TOTAL_PIXELS      = LANDSCAPE_WIDTH * LANDSCAPE_HEIGHT  # 37,888 pixels (100% of screen)
TRAIL_MASK        = TRAIL_CAP - 1
MIN_PARTIAL_MUX   = 16                                  # SSD1680 datasheet minimum MUX = 16

COLOR_BLACK       = 0
COLOR_WHITE       = 1

MODE_DRAW         = 1       # KEY1: 一般手寫
MODE_TRAIL        = 2       # KEY2: 逐像素拖曳模式

CLK_PIN           = 10
DIN_PIN           = 11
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

PARTIAL_OPT_37    = bytes([0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00])
BOOSTER_POR_0C    = bytes([0x8B, 0x9C, 0x96, 0x0F])     # 90 ms POR soft-start
BOOSTER_FAST_0C   = bytes([0x8B, 0x9C, 0x96, 0x00])     # 30 ms fast soft-start (HV Ready verified)

FR_HZ_TABLE       = (15, 25, 50, 75, 100, 125, 150, 175)

# Per-pixel 1-byte state machine encoding in pix_state[y_phys * 128 + x_phys]:
#   0          : ST_IDLE_WHITE      -> (Old=1, New=1) = L3 (White anti-bias / 0V)
#   1 .. 63    : ST_ERASE_FIN_W     -> (Old=0, New=1) = L1 (White), counts down to 0
#   65 .. 95   : ST_ERASE_PRE_W     -> (Old=0, New=1) = L1 (White), counts down to 64 -> SHAKE_B / FIN_W
#   97 .. 127  : ST_ERASE_SHAKE_B   -> (Old=1, New=0) = L2 (Black), counts down to 96 -> FIN_W
#   128        : ST_IDLE_BLACK      -> (Old=0, New=0) = L0 (0 V Hold)
#   129 .. 255 : ST_DRAW            -> (Old=1, New=0) = L2 (Black), counts down to 128 (up to 127 steps!)
ST_IDLE_WHITE      = 0
ST_ERASE_PRE_BASE  = 64
ST_ERASE_SHK_BASE  = 96
ST_IDLE_BLACK      = 128
ST_DRAW_BASE       = 128


# =============================================================================
# SSD1680 LUT 動態建構器（依 Datasheet Rev 0.14 Fig 6-6）
# =============================================================================
_V_HOLD  = 0  # 00: VSS (0 V) / L4: DCVCOM
_V_BLACK = 1  # 01: VSH1 (+15 V) / L4: VSH1+DCVCOM
_V_WHITE = 2  # 10: VSL  (-15 V) / L4: VSL+DCVCOM


def _pack_phases(pa=0, pb=0, pc=0, pd=0):
    return ((pa & 3) << 6) | ((pb & 3) << 4) | ((pc & 3) << 2) | (pd & 3)


def _build_lut(groups, frame_rate=None, xon_ab_mask=0, xon_cd_mask=0):
    """
    Build a 153-byte SSD1680 LUT for command 0x32.
    Group tuple:
      11-tuple: (l0, l1, l2, l3, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp)
      12-tuple: (l0, l1, l2, l3, l4, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp)
    Timing bytes per group: [TP_A, TP_B, SR_AB, TP_C, TP_D, SR_CD, RP]
    """
    if frame_rate is None:
        frame_rate = LUT_FRAME_RATE
    lut = bytearray(153)
    for g_idx, g in enumerate(groups):
        if len(g) == 12:
            l0, l1, l2, l3, l4, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp = g
        else:
            l0, l1, l2, l3, tp_a, tp_b, sr_ab, tp_c, tp_d, sr_cd, rp = g
            l4 = 0
        lut[0  + g_idx] = l0 & 0xFF
        lut[12 + g_idx] = l1 & 0xFF
        lut[24 + g_idx] = l2 & 0xFF
        lut[36 + g_idx] = l3 & 0xFF
        lut[48 + g_idx] = l4 & 0xFF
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

    # XON bit packing per Figure 6-6 (Bytes 150..152):
    # Byte 150 + (g // 4): each group uses 2 bits [AB, CD] from MSB to LSB
    for g_idx in range(12):
        byte_idx = 150 + (g_idx >> 2)
        shift = 6 - ((g_idx & 3) << 1)
        if (xon_ab_mask >> g_idx) & 1:
            lut[byte_idx] |= (1 << (shift + 1))
        if (xon_cd_mask >> g_idx) & 1:
            lut[byte_idx] |= (1 << shift)

    return bytes(lut)


def build_all_luts():
    """Build custom KEY0 clear LUT, 1-tick active pipeline LUT, and neutral settle LUT."""
    # 1) WF_CLEAR_CUSTOM: Full-screen flash clear (Black <-> White cycles -> Settle)
    clear_cycles = max(1, CLEAR_FLASH_CYCLES)
    l4_clr = _pack_phases(_V_WHITE, _V_BLACK, _V_HOLD) if CLEAR_USE_AC_VCOM else 0
    xon_ab = 1 if CLEAR_USE_XON else 0
    wf_clear = _build_lut([
        (
            _pack_phases(_V_BLACK, _V_WHITE, _V_BLACK),  # L0 -> ends Black
            _pack_phases(_V_BLACK, _V_WHITE, _V_WHITE),  # L1 -> ends White
            _pack_phases(_V_BLACK, _V_WHITE, _V_BLACK),  # L2 -> ends Black
            _pack_phases(_V_BLACK, _V_WHITE, _V_WHITE),  # L3 -> ends White
            l4_clr,
            CLEAR_PHASE_BLACK_FRAMES,
            CLEAR_PHASE_WHITE_FRAMES,
            clear_cycles - 1,
            CLEAR_FINAL_SETTLE_FRAMES,
            0, 0, 0,
        ),
    ], frame_rate=CLEAR_FRAME_RATE, xon_ab_mask=xon_ab, xon_cd_mask=0)

    # 2) WF_PIPELINE_TICK: Single-tick per-pixel active LUT (paired with EOPT=0x07)
    #    Default L0=0V, L3=0V -> 98% of Source lines rest at 0V (Vgs=-20V hard OFF),
    #    preventing -15V source bleed from fading outer borders or untouched black ink!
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
    ], frame_rate=LUT_FRAME_RATE)

    # 3) WF_BALANCE_REFRESH: Periodic 2-phase balanced maintenance tick (EOPT=0x07 safe!)
    #    Phase A (tick_frames): L0=BLACK + L3=WHITE (symmetrical anti-fade & anti-gray)
    #                           while L1/L2 still deliver exact 1-tick draw/erase pulse
    #    Phase B (1 frame)    : ALL 0V so Source lines ALWAYS latch back to 0V before EOPT=0x07!
    wf_balance = _build_lut([
        (
            _pack_phases(_V_BLACK, _V_HOLD),
            _pack_phases(_V_WHITE, _V_HOLD),
            _pack_phases(_V_BLACK, _V_HOLD),
            _pack_phases(_V_WHITE, _V_HOLD),
            tick_frames,
            1, 0, 0, 0, 0, 0,
        ),
    ], frame_rate=LUT_FRAME_RATE)

    # 4) WF_NEUTRAL_SETTLE: Burst-end discharge LUT (paired with EOPT=0x22)
    #    Optional 1-frame symmetrical L0=BLACK/L3=WHITE polish -> 1-frame all-0V clean discharge
    if PIPE_SETTLE_BALANCE:
        wf_settle = _build_lut([
            (
                _pack_phases(_V_BLACK, _V_HOLD),
                _pack_phases(_V_HOLD,  _V_HOLD),
                _pack_phases(_V_HOLD,  _V_HOLD),
                _pack_phases(_V_WHITE, _V_HOLD),
                1,
                1, 0, 0, 0, 0, 0,
            ),
        ], frame_rate=LUT_FRAME_RATE)
    else:
        wf_settle = _build_lut([
            (
                _pack_phases(_V_HOLD),
                _pack_phases(_V_HOLD),
                _pack_phases(_V_HOLD),
                _pack_phases(_V_HOLD),
                1,
                0, 0, 0, 0, 0, 0,
            ),
        ], frame_rate=LUT_FRAME_RATE)

    return wf_clear, wf_pipe, wf_balance, wf_settle


WF_CLEAR_CUSTOM, WF_PIPELINE_TICK, WF_BALANCE_REFRESH, WF_NEUTRAL_SETTLE = build_all_luts()


def compute_temp_scale(temp_c):
    """Return gentle step-count scale factor for glass temperature (1.00 @ 25°C)."""
    if not TEMP_COMP_ENABLE or temp_c is None:
        return 1.0
    scale = 1.0 + (TEMP_COMP_REF_C - temp_c) * TEMP_COMP_SLOPE_PER_C
    if scale < 0.75:
        scale = 0.75
    elif scale > 1.45:
        scale = 1.45
    return scale


def _clamp_partial_window(min_y, max_y):
    """Clamp inclusive [min_y, max_y] to valid SSD1680 Gate scan (start, mux >= 16)."""
    if not PIPE_PARTIAL_MUX_ENABLE:
        return 0, EPD_PHYS_HEIGHT
    if min_y < 0:
        min_y = 0
    if max_y >= EPD_PHYS_HEIGHT:
        max_y = EPD_PHYS_HEIGHT - 1
    span = max_y - min_y + 1
    if span < MIN_PARTIAL_MUX:
        start = min_y
        if start + MIN_PARTIAL_MUX > EPD_PHYS_HEIGHT:
            start = EPD_PHYS_HEIGHT - MIN_PARTIAL_MUX
        return start, MIN_PARTIAL_MUX
    return min_y, span


# =============================================================================
# Native Viper Pipeline Engine (~0.1 - 0.8 ms on Pico 2 W) + Python Fallbacks
# Return packing of _pipeline_step_fast:
#   0 -> completely idle (no dirty rows at all)
#   else: (1 << 20) | (has_drive << 19) | (min_y << 9) | max_y
#     - has_drive = 1 if >=1 row emitted active drive pulses (L1/L2) this tick
#     - [min_y..max_y] covers ALL rows written into old_buf/new_buf (active + cleanup)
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
        has_drive = 0
        min_y = 300
        max_y = -1
        y = 0
        while y < 296:
            ra = row_active[y]
            if ra != 0:
                if min_y == 300:
                    min_y = y
                max_y = y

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
                            # ST_IDLE_WHITE -> (1, 1) L3
                            old_b |= 1
                            new_b |= 1
                        elif st == 128:
                            # ST_IDLE_BLACK -> (0, 0) L0=0V
                            pass
                        elif st > 128:
                            # ST_DRAW (129..255) -> (1, 0) L2=BLACK
                            old_b |= 1
                            row_had_drive = 1
                            nst = st - 1
                            pix_state[p] = nst
                            if nst > 128:
                                row_still_drive = 1
                        elif st > 96:
                            # ST_ERASE_SHAKE_B (97..127) -> (1, 0) L2=BLACK
                            old_b |= 1
                            row_had_drive = 1
                            nst = st - 1
                            if nst == 96:
                                nst = fin_w
                            pix_state[p] = nst
                            if nst != 0:
                                row_still_drive = 1
                        elif st > 64:
                            # ST_ERASE_PRE_W (65..95) -> (0, 1) L1=WHITE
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
                            # ST_ERASE_FIN_W (1..63) -> (0, 1) L1=WHITE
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
                    has_drive = 1
                if row_still_drive != 0:
                    row_active[y] = 2
                elif row_had_drive != 0:
                    # Needs 1 cleanup pass on next tick so settled (0,0)/(1,1) flushes to EPD RAM
                    row_active[y] = 1
                else:
                    row_active[y] = 0
            y += 1

        if max_y < 0:
            return 0
        return (1 << 20) | (has_drive << 19) | (min_y << 9) | max_y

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
        has_drive = 0
        min_y = 300
        max_y = -1
        for y in range(296):
            ra = row_active[y]
            if ra == 0:
                continue
            if min_y == 300:
                min_y = y
            max_y = y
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
                has_drive = 1
            if row_still_drive:
                row_active[y] = 2
            elif row_had_drive:
                row_active[y] = 1
            else:
                row_active[y] = 0
        if max_y < 0:
            return 0
        return (1 << 20) | (has_drive << 19) | (min_y << 9) | max_y

    _VIPER_ENABLED = False


# =============================================================================
# Shared Hardware Interface (HW SPI Write + Zero-Rewiring Bidirectional Read)
# =============================================================================
class HardwareConfig:
    def __init__(self, i2c_addr=TOUCH_I2C_ADDR):
        self.reset_pin = Pin(RST_PIN, Pin.OUT, value=1)
        self.busy_pin  = Pin(BUSY_PIN, Pin.IN)
        self.cs_pin    = Pin(CS_PIN, Pin.OUT, value=1)
        self.dc_pin    = Pin(DC_PIN, Pin.OUT, value=0)

        self.trst_pin  = Pin(TRST_PIN, Pin.OUT, value=1)
        self.int_pin   = Pin(INT_PIN, Pin.IN)

        self.key0      = Pin(KEY0_PIN, Pin.IN, Pin.PULL_UP)
        self.key1      = Pin(KEY1_PIN, Pin.IN, Pin.PULL_UP)
        self.key2      = Pin(KEY2_PIN, Pin.IN, Pin.PULL_UP)

        self.spi = None
        self.init_hw_spi()

        self.address = i2c_addr
        self.i2c = I2C(1, scl=Pin(7), sda=Pin(6), freq=I2C_FREQ)

        try:
            self.led = Pin("LED", Pin.OUT)
        except Exception:
            self.led = None

        self._one_byte = bytearray(1)
        self._reg2     = bytearray(2)
        self._reg3     = bytearray(3)

    def init_hw_spi(self):
        """Initialize SPI1 with explicit SCK/MOSI and reclaim GP8 (default MISO) as DC_PIN."""
        self.cs_pin.value(1)
        if self.spi is not None:
            try:
                self.spi.deinit()
            except Exception:
                pass
        self.spi = SPI(
            1,
            baudrate=SPI_BAUDRATE,
            polarity=0,
            phase=0,
            sck=Pin(CLK_PIN),
            mosi=Pin(DIN_PIN),
        )
        self.dc_pin = Pin(DC_PIN, Pin.OUT, value=0)

    def spi_write_byte(self, val):
        self._one_byte[0] = val
        self.spi.write(self._one_byte)

    def spi_write_buf(self, buf):
        self.spi.write(buf)

    def probe_ssd1680_otp_and_temp(self):
        """
        Temporarily switch GP10/GP11 to half-duplex bit-bang SPI to read:
          - 0x1B Glass Temperature (12-bit 2's complement, 0.0625 C/LSB)
          - 0x2D Factory OTP VCOM (Byte 1, valid 0x04-grid 0x08..0x78)
        Then cleanly restores Hardware SPI1. Returns (temp_c, vcom_reg).
        """
        temp_c = None
        vcom_reg = EPD_V_VCOM
        try:
            self.cs_pin.value(1)
            if self.spi is not None:
                self.spi.deinit()
                self.spi = None
            clk = Pin(CLK_PIN, Pin.OUT, value=0)
            dc  = Pin(DC_PIN, Pin.OUT, value=0)
            cs  = self.cs_pin
            rst = self.reset_pin
            busy = self.busy_pin

            def _wait_b():
                t0 = utime.ticks_ms()
                while busy.value() == 1:
                    if utime.ticks_diff(utime.ticks_ms(), t0) > 2000:
                        return
                    utime.sleep_ms(1)

            def _bb_w(sda, val):
                for i in range(7, -1, -1):
                    clk.value(0)
                    sda.value((val >> i) & 1)
                    utime.sleep_us(2)
                    clk.value(1)
                    utime.sleep_us(2)
                clk.value(0)

            def _bb_r(sda_in):
                val = 0
                for _ in range(8):
                    clk.value(0)
                    utime.sleep_us(2)
                    clk.value(1)
                    utime.sleep_us(2)
                    val = (val << 1) | sda_in.value()
                clk.value(0)
                return val

            def _cmd(c, data=()):
                sda = Pin(DIN_PIN, Pin.OUT, value=0)
                cs.value(0)
                dc.value(0)
                _bb_w(sda, c)
                if data:
                    dc.value(1)
                    for b in data:
                        _bb_w(sda, b)
                cs.value(1)

            def _read(c, n):
                sda = Pin(DIN_PIN, Pin.OUT, value=0)
                cs.value(0)
                dc.value(0)
                _bb_w(sda, c)
                dc.value(1)
                sda_in = Pin(DIN_PIN, Pin.IN)
                utime.sleep_us(5)
                out = bytearray(n)
                for idx in range(n):
                    out[idx] = _bb_r(sda_in)
                cs.value(1)
                return out

            rst.value(1)
            utime.sleep_ms(10)
            rst.value(0)
            utime.sleep_ms(2)
            rst.value(1)
            utime.sleep_ms(15)
            _wait_b()

            _cmd(0x12)              # SWRESET
            _wait_b()
            _cmd(0x18, (0x80,))     # Internal glass temp sensor
            _cmd(0x22, (0xB0,))     # Clock ON + Load Temp + Load OTP (no display)
            _cmd(0x20)
            _wait_b()

            st_b  = _read(0x2F, 1)[0]
            raw_t = _read(0x1B, 2)
            otp   = _read(0x2D, 11)

            _cmd(0x22, (0x01,))     # Clock OFF cleanly
            _cmd(0x20)
            _wait_b()

            if (st_b & 0x03) == 0x01:
                raw12 = ((raw_t[0] << 8) | raw_t[1]) >> 4
                if raw12 & 0x800:
                    raw12 -= 0x1000
                t_val = raw12 * 0.0625
                if -20.0 <= t_val <= 70.0:
                    temp_c = t_val

                v = otp[1]
                if EPD_AUTO_OTP_VCOM and 0x08 <= v <= 0x78 and (v & 0x03) == 0:
                    vcom_reg = v
        except Exception as e:
            print("OTP/Temp probe fallback:", e)
        finally:
            self.init_hw_spi()

        return temp_c, vcom_reg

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
# 2.9" e-Paper Driver (Dual-RAM 0x24 + 0x26 Turbo Pipeline + Partial Gate Scan)
# =============================================================================
class EPD_2in9_Pipeline:
    def __init__(self, hw):
        self.hw = hw
        self.width = LANDSCAPE_WIDTH
        self.height = LANDSCAPE_HEIGHT

        # Dual physical buffers (128x296 MONO_HLSB = 4,736 bytes each) + zero-copy views
        self.old_phys = bytearray(EPD_PHYS_WIDTH * EPD_PHYS_HEIGHT // 8)
        self.new_phys = bytearray(EPD_PHYS_WIDTH * EPD_PHYS_HEIGHT // 8)
        self._old_mv  = memoryview(self.old_phys)
        self._new_mv  = memoryview(self.new_phys)

        self.vcom_reg = EPD_V_VCOM
        self._partial_powered = False
        self._lut_mode = "none"       # "none", "pipe", "balance", "settle"
        self._needs_discharge = False
        self._ticks_since_bal = 0
        self._cur_start = -1
        self._cur_mux = -1

    def set_vcom_reg(self, vcom_reg):
        self.vcom_reg = vcom_reg

    def is_partial_powered(self):
        return self._partial_powered

    def needs_discharge(self):
        return self._needs_discharge

    def is_busy(self):
        return self.hw.busy_pin.value() == 1

    def wait_busy(self, timeout_ms=8000):
        t0 = utime.ticks_ms()
        while self.hw.busy_pin.value() == 1:
            if utime.ticks_diff(utime.ticks_ms(), t0) > timeout_ms:
                print("WARNING: EPD BUSY timeout!")
                return False
            utime.sleep_ms(1)
        return True

    def reset(self):
        self.hw.reset_pin.value(1)
        utime.sleep_ms(CLEAR_RESET_HOLD_MS)
        self.hw.reset_pin.value(0)
        utime.sleep_ms(CLEAR_RESET_LOW_MS)
        self.hw.reset_pin.value(1)
        utime.sleep_ms(CLEAR_RESET_HOLD_MS)
        self._partial_powered = False
        self._lut_mode = "none"
        self._needs_discharge = False
        self._cur_start = -1
        self._cur_mux = -1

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

    def set_mux_and_start(self, mux_lines, gate_start):
        if mux_lines == self._cur_mux and gate_start == self._cur_start:
            return
        m = mux_lines - 1
        self.send_command(0x01)
        self.send_data(m & 0xFF)
        self.send_data((m >> 8) & 0x01)
        self.send_data(0x00)
        self.send_command(0x0F)
        self.send_data(gate_start & 0xFF)
        self.send_data((gate_start >> 8) & 0x01)
        self.set_window(0, gate_start, EPD_PHYS_WIDTH - 1, gate_start + mux_lines - 1)
        self._cur_mux = mux_lines
        self._cur_start = gate_start

    def set_window(self, x_start, y_start, x_end, y_end):
        self.send_command(0x44)
        self.send_data((x_start >> 3) & 0xFF)
        self.send_data((x_end >> 3) & 0xFF)
        self.send_command(0x45)
        self.send_data(y_start & 0xFF)
        self.send_data((y_start >> 8) & 0xFF)
        self.send_data(y_end & 0xFF)
        self.send_data((y_end >> 8) & 0xFF)

    def set_cursor(self, x, y, wait=False):
        self.send_command(0x4E)
        self.send_data((x >> 3) & 0xFF)
        self.send_command(0x4F)
        self.send_data(y & 0xFF)
        self.send_data((y >> 8) & 0xFF)
        if wait:
            self.wait_busy()

    def auto_fill_white_both_rams(self):
        """Hardware Auto-Write both RAMs all-white (~1.01 ms vs 8.25 ms SPI)."""
        self.send_command(0x46)
        self.send_data(0xE5)
        self.wait_busy()
        self.send_command(0x47)
        self.send_data(0xE5)
        self.wait_busy()

    def _load_lut_with_voltages(self, lut, eopt):
        self.send_command(0x32)
        self.send_data_buf(lut)
        self.wait_busy()
        self.send_command(0x3F)
        self.send_data(eopt)
        self.send_command(0x03)
        self.send_data(EPD_V_VGH)
        self.send_command(0x04)
        self.send_data(EPD_V_VSH1)
        self.send_data(EPD_V_VSH2)
        self.send_data(EPD_V_VSL)
        self.send_command(0x2C)
        self.send_data(self.vcom_reg)

    def init(self):
        self.reset()
        self.wait_busy()

        self.send_command(0x12)  # SWRESET
        self.wait_busy()

        self.send_command(0x11)  # Data entry mode: X inc, Y inc (0x03)
        self.send_data(0x03)

        self.set_mux_and_start(EPD_PHYS_HEIGHT, 0)

        self.send_command(0x21)  # Display update control: Normal RAM, S8..S167
        self.send_data(0x00)
        self.send_data(0x80)

        self.send_command(0x3C)  # Border = VCOM
        self.send_data(0x80)

        self.set_cursor(0, 0, wait=True)

    def display_base_landscape(self, land_buf):
        """Full refresh (blocking). Transposes land_buf into BOTH old_phys and new_phys."""
        _transpose_fast(land_buf, self.new_phys)
        self.old_phys[:] = self.new_phys

        self.set_mux_and_start(EPD_PHYS_HEIGHT, 0)
        self.set_cursor(0, 0, wait=False)
        self.send_command(0x24)  # New RAM
        self.send_data_buf(self.new_phys)

        self.set_cursor(0, 0, wait=False)
        self.send_command(0x26)  # Old RAM
        self.send_data_buf(self.old_phys)

        passes = max(1, CLEAR_PASS_COUNT)
        t0 = utime.ticks_ms()
        if CLEAR_USE_OTP:
            for _ in range(passes):
                self.send_command(0x22)
                self.send_data(0xF7)
                self.send_command(0x20)
                self.wait_busy(timeout_ms=8000)
        else:
            if CLEAR_USE_AC_VCOM:
                # Datasheet p.27: reduce glitch when ACVCOM toggles
                self.send_command(0x2B)
                self.send_data(0x04)
                self.send_data(0x63)
            self.send_command(0x0C)
            self.send_data_buf(BOOSTER_FAST_0C if EPD_FAST_BOOSTER_0C else BOOSTER_POR_0C)
            self._load_lut_with_voltages(WF_CLEAR_CUSTOM, EPD_V_EOPT_NORMAL)
            for _ in range(passes):
                self.send_command(0x22)
                self.send_data(0xC7)
                self.send_command(0x20)
                self.wait_busy(timeout_ms=8000)
        elapsed = utime.ticks_diff(utime.ticks_ms(), t0)
        tag = "OTP" if CLEAR_USE_OTP else ("XON" if CLEAR_USE_XON else "CUSTOM")
        print("Clear [{} x{}]: {} ms".format(tag, passes, elapsed))
        self._partial_powered = False
        self._lut_mode = "none"
        self._needs_discharge = False

    def _begin_pipeline_session(self):
        self.send_command(0x37)
        self.send_data_buf(PARTIAL_OPT_37)

        self.send_command(0x3C)
        self.send_data(0x80)

        self.send_command(0x0C)
        self.send_data_buf(BOOSTER_FAST_0C if EPD_FAST_BOOSTER_0C else BOOSTER_POR_0C)

        active_eopt = EPD_V_EOPT_KEEP if PIPE_USE_EOPT_KEEP else EPD_V_EOPT_NORMAL
        self._load_lut_with_voltages(WF_PIPELINE_TICK, active_eopt)
        self._lut_mode = "pipe"

        self.send_command(0x22)
        self.send_data(0xC0)     # Clock & Analog ON once for session (~31.6 ms with fast 0x0C)
        self.send_command(0x20)
        self.wait_busy()

        self._partial_powered = True
        self._needs_discharge = False
        self._ticks_since_bal = 0

    def _ensure_lut_mode(self, mode):
        if self._lut_mode == mode:
            return
        if mode == "pipe":
            active_eopt = EPD_V_EOPT_KEEP if PIPE_USE_EOPT_KEEP else EPD_V_EOPT_NORMAL
            self._load_lut_with_voltages(WF_PIPELINE_TICK, active_eopt)
        elif mode == "balance":
            active_eopt = EPD_V_EOPT_KEEP if PIPE_USE_EOPT_KEEP else EPD_V_EOPT_NORMAL
            self._load_lut_with_voltages(WF_BALANCE_REFRESH, active_eopt)
        elif mode == "settle":
            self._load_lut_with_voltages(WF_NEUTRAL_SETTLE, EPD_V_EOPT_NORMAL)
        self._lut_mode = mode

    def sync_ram_window(self, start, mux):
        """Write ONLY active [start .. start+mux-1] rows to both 0x26 and 0x24 RAMs."""
        self.set_mux_and_start(mux, start)
        b0 = start * ROW_BYTES
        b1 = (start + mux) * ROW_BYTES

        self.set_cursor(0, start, wait=False)
        self.send_command(0x26)
        self.send_data_buf(self._old_mv[b0:b1])

        self.set_cursor(0, start, wait=False)
        self.send_command(0x24)
        self.send_data_buf(self._new_mv[b0:b1])

    def fire_pipeline_tick_async(self, start, mux):
        """
        Blast ONLY the active window [start .. start+mux-1] to 0x26 & 0x24 RAMs
        (~1.1-2.4 ms SPI) and fire one non-blocking Mode 2 tick (0x22 0x0C, ~5.9 ms @ FR7+EOPT07).
        Every PIPE_BALANCE_INTERVAL ticks, inserts 1 symmetrical balance+0V tick (~11.5 ms).
        """
        if self.is_busy():
            return False
        if not self._partial_powered:
            self._begin_pipeline_session()

        self._ticks_since_bal += 1
        if PIPE_BALANCE_INTERVAL > 0 and self._ticks_since_bal >= PIPE_BALANCE_INTERVAL:
            self._ensure_lut_mode("balance")
            self._ticks_since_bal = 0
        else:
            self._ensure_lut_mode("pipe")

        self.sync_ram_window(start, mux)

        self.send_command(0x22)
        self.send_data(0x0C)     # Mode 2 Display ONLY, keep Analog & Clock ON
        self.send_command(0x20)
        if PIPE_USE_EOPT_KEEP:
            self._needs_discharge = True
        return True

    def fire_discharge_tick_async(self, start, mux):
        """
        Fire 1 clean non-blocking EOPT=0x22 discharge tick when a stroke burst finishes,
        polishing settled black/white symmetrically and discharging Source lines to 0V!
        """
        if not self._partial_powered or not self._needs_discharge:
            return False
        if self.is_busy():
            return False

        self._ensure_lut_mode("settle")
        self.set_mux_and_start(mux, start)
        self.send_command(0x22)
        self.send_data(0x0C)
        self.send_command(0x20)
        self._needs_discharge = False
        self._ticks_since_bal = 0
        return True

    def end_pipeline_session(self):
        if not self._partial_powered:
            return
        self.wait_busy()
        if self._needs_discharge:
            self._ensure_lut_mode("settle")
            self.send_command(0x22)
            self.send_data(0x0C)
            self.send_command(0x20)
            self.wait_busy()
            self._needs_discharge = False
        self.send_command(0x22)
        self.send_data(0x03)     # Disable Analog + Disable Clock (NEVER double-sent!)
        self.send_command(0x20)
        self.wait_busy()
        self._partial_powered = False
        self._lut_mode = "none"
        self.set_mux_and_start(EPD_PHYS_HEIGHT, 0)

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
# Handwriting Application — Method 2 Turbo Full-Screen Per-Pixel Pipeline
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
        self.trail_ref  = bytearray(TOTAL_PIXELS)       # 37.0 KB: crossing-stroke ref count
        self._tx = array("H", range(TRAIL_CAP))         # uint16 X: 0..295 (32 KB for 16384)
        self._ty = bytearray(TRAIL_CAP)                 # uint8  Y: 0..127 (16 KB for 16384)
        self._tt = array("I", range(TRAIL_CAP))         # uint32 ticks_ms  (64 KB for 16384)
        self._q_head = 0
        self._q_tail = 0
        self._q_count = 0

        self.mode = MODE_DRAW
        self._has_work = False
        self._last_win_start = 0
        self._last_win_mux = MIN_PARTIAL_MUX

        # Temperature-compensated runtime step counts (updated via 0x1B probe)
        self.glass_temp_c = TEMP_COMP_REF_C
        self._draw_steps = 1
        self._pre_w = 0
        self._shk_b = 0
        self._fin_w = 1
        self._apply_temp_compensation(TEMP_COMP_REF_C)

        self.last_pt = None
        self.last_touch_ms = 0
        self.last_tick_ms = 0
        self._tick_start_ms = None
        self._tick_count = 0

        self.prev_keys = [1, 1, 1]
        self.last_key_ms = 0

    def _apply_temp_compensation(self, temp_c):
        if temp_c is not None:
            self.glass_temp_c = temp_c
        scale = compute_temp_scale(self.glass_temp_c)
        self._draw_steps = min(max(1, int(PIPE_DRAW_MAX_STEPS * scale + 0.5)), 127)
        self._pre_w = min(max(0, int(PIPE_ERASE_PRE_WHITE * scale + 0.5)), 31)
        self._shk_b = min(max(0, int(PIPE_ERASE_SHAKE_BLACK * scale + 0.5)), 31)
        self._fin_w = min(max(1, int(PIPE_ERASE_FINAL_WHITE * scale + 0.5)), 63)

    def _draw_state_code(self):
        return ST_DRAW_BASE + self._draw_steps

    def _erase_state_code(self):
        if self._pre_w > 0:
            return ST_ERASE_PRE_BASE + self._pre_w
        if self._shk_b > 0:
            return ST_ERASE_SHK_BASE + self._shk_b
        return self._fin_w

    def _probe_panel(self):
        temp_c, vcom_reg = self.hw.probe_ssd1680_otp_and_temp()
        self.epd.set_vcom_reg(vcom_reg)
        self._apply_temp_compensation(temp_c)
        print("Panel Probe -> Temp={:.2f}C | VCOM=0x{:02X} ({:.2f}V) | Steps: Draw={}, Erase={}/{}/{}".format(
            self.glass_temp_c, vcom_reg, -0.025 * vcom_reg,
            self._draw_steps, self._pre_w, self._shk_b, self._fin_w
        ))

    def _blink_led(self, state):
        if self.hw.led is not None:
            self.hw.led.value(state)

    def _draw_brush_key1(self, px, py):
        """Stamp 2x2 permanent black brush into static_buf & enqueue into black pipeline."""
        sbuf = self.static_buf
        pstate = self.pix_state
        r_act = self.row_active
        draw_st = self._draw_state_code()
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
        draw_st = self._draw_state_code()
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
        erase_st = self._erase_state_code()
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

        hz_label = "{}Hz".format(FR_HZ_TABLE[LUT_FRAME_RATE & 7])
        fb.text(hz_label, 250, 4, COLOR_BLACK)

    def _sync_toolbar_to_pipeline(self):
        """Diff toolbar region (y=0..15) in static_buf against pix_state so mode switches cleanly."""
        sbuf = self.static_buf
        pstate = self.pix_state
        r_act = self.row_active
        draw_st = self._draw_state_code()
        erase_st = self._erase_state_code()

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
        for yy in range(TOOLBAR_HEIGHT):
            byte_row = (yy >> 3) * 296
            bit_mask = 1 << (yy & 7)
            x_p = 127 - yy
            for xx in range(LANDSCAPE_WIDTH):
                if (sbuf[byte_row + xx] & bit_mask) == 0:
                    pstate[(xx << 7) + x_p] = ST_IDLE_BLACK

    def clear_all(self, wait_prev=True, reprobe=True):
        """KEY0: Wipe all strokes + pipeline states, re-sense glass temp, and run full clear."""
        print("KEY0 -> Clear screen")
        self._blink_led(1)
        self._q_head = 0
        self._q_tail = 0
        self._q_count = 0
        _fill_buf(self.trail_ref, TOTAL_PIXELS, 0)
        self.last_pt = None
        self._has_work = False
        self._tick_start_ms = None

        if wait_prev:
            self.epd.end_pipeline_session()
            self.epd.wait_busy()

        if reprobe and (EPD_AUTO_OTP_VCOM or TEMP_COMP_ENABLE):
            self._probe_panel()

        self.static_fb.fill(COLOR_WHITE)
        self._draw_toolbar_to_static()

        self.epd.init()
        self.epd.display_base_landscape(self.static_buf)
        self._sync_full_screen_settled()
        self._blink_led(0)

    def set_mode(self, new_mode):
        if self.mode == new_mode:
            return
        self.mode = new_mode
        self.last_pt = None
        mode_name = "DRAW (Turbo)" if new_mode == MODE_DRAW else "TRAIL ({:.1f}s Turbo)".format(TRAIL_TTL_MS / 1000.0)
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
            self.clear_all(wait_prev=True, reprobe=True)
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

    def _step_pipeline_once(self, now_ms):
        """Advance pipeline 1 tick, driving ONLY the active partial MUX window."""
        res = _pipeline_step_fast(
            self.pix_state,
            self.row_active,
            self.epd.old_phys,
            self.epd.new_phys,
            self._shk_b,
            self._fin_w,
        )
        if res == 0:
            # Nothing left dirty; if EOPT=0x07 burst just ended, discharge cleanly once!
            if self.epd.needs_discharge():
                if self.epd.fire_discharge_tick_async(self._last_win_start, self._last_win_mux):
                    self.last_tick_ms = now_ms
            self._has_work = False
            return

        has_drive = (res >> 19) & 1
        min_y = (res >> 9) & 0x1FF
        max_y = res & 0x1FF
        start, mux = _clamp_partial_window(min_y, max_y)
        self._last_win_start = start
        self._last_win_mux = mux

        if has_drive:
            if self.epd.fire_pipeline_tick_async(start, mux):
                self.last_tick_ms = now_ms
                self._tick_start_ms = now_ms
        else:
            # Final cleanup rows settled -> flush settled (0,0)/(1,1) into EPD RAM
            # and fire 1 clean EOPT=0x22 neutral discharge tick so ink never fades!
            if self.epd.is_partial_powered():
                self.epd.sync_ram_window(start, mux)
                if self.epd.needs_discharge():
                    if self.epd.fire_discharge_tick_async(start, mux):
                        self.last_tick_ms = now_ms
            self._has_work = False

    def run(self):
        utime.sleep_ms(100)
        gc.collect()
        free_kb = gc.mem_free() // 1024 if hasattr(gc, "mem_free") else -1
        hz = FR_HZ_TABLE[LUT_FRAME_RATE & 7]
        print("1/3 Init Method-2 Turbo (Viper={}, FR={} [{}Hz], EOPT={}, PartialMUX={}, FreeRAM={}KB)...".format(
            _VIPER_ENABLED, LUT_FRAME_RATE, hz,
            "0x07" if PIPE_USE_EOPT_KEEP else "0x22",
            PIPE_PARTIAL_MUX_ENABLE, free_kb
        ))
        self.clear_all(wait_prev=False, reprobe=True)
        print("2/3 Init ICNT86 Touch...")
        self.tp.init()
        print("3/3 Ready! KEY0=Clear | KEY1=Draw | KEY2=Per-Pixel Trail")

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
                    if self._tick_count <= 5 or self._tick_count % 50 == 0:
                        print("Turbo tick #{}: {} ms (MUX={} @ {})".format(
                            self._tick_count, elapsed, self._last_win_mux, self._last_win_start
                        ))

                if self._has_work:
                    self._step_pipeline_once(now_ms)
                elif self.epd.is_partial_powered():
                    if self.epd.needs_discharge():
                        if self.epd.fire_discharge_tick_async(self._last_win_start, self._last_win_mux):
                            self.last_tick_ms = now_ms
                    elif utime.ticks_diff(now_ms, self.last_tick_ms) >= IDLE_POWERDOWN_MS:
                        self.epd.end_pipeline_session()

            if self._has_work:
                utime.sleep_us(200)
            else:
                utime.sleep_ms(1)


if __name__ == "__main__":
    app = HandwritingApp()
    app.run()
