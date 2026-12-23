# FPV 類比影像解碼流程

本文說明 `fpv-sdr` 如何把 SDR 收到的 IQ 變成畫面，並說明 AM 訊號的振幅換算。

> [!NOTE]
> 預設解調方式是 FM。AM 用 `am` 指令或 `--demod am` 切換，實作在 [fpv_am.py](../fpv_am.py) 與 `viewer._connect_am()`。
> 第 3–6 節以 FM 為主，AM 不同的地方集中在第 7 節。AM 目前只以模擬訊號驗證過，還沒有用真實發射機測試。

## 目錄

1. [整體流程](#1-整體流程)
2. [背景：複合視訊的準位與時序](#2-背景複合視訊的準位與時序)
3. [掃描：找出 FPV 訊號](#3-掃描找出-fpv-訊號)
4. [FM 解調與準位換算](#4-fm-解調與準位換算)
5. [同步解碼狀態機](#5-同步解碼狀態機)
6. [像素重組與顯示](#6-像素重組與顯示)
7. [AM 訊號的振幅換算](#7-am-訊號的振幅換算)
8. [現有程式碼的限制](#8-現有程式碼的限制)
9. [參數與除錯對照](#9-參數與除錯對照)
10. [驗證方式與資料來源](#10-驗證方式與資料來源)

---

## 1. 整體流程

```mermaid
flowchart TD
    A[fpv_scanner.sh<br/>指令介面、各 SDR 預設值] -->|scan| B[fpv_detect.py<br/>FFT 掃描 + 載波確認]
    A -->|set / freq| C
    B -->|HIT 頻道 頻率| C[fpv_viewer.py<br/>解碼 flowgraph]
    C --> D[IQ 複數取樣]
    D --> E[DC blocker<br/>AM 與 UHD 類裝置略過]
    E --> F[IF offset 混頻<br/>AM 預設 3 MHz，FM 選用]
    F -->|FM| G[quadrature_demod_cf<br/>FM 解調 × contrast]
    F -->|AM| G2[通道濾波 → complex_to_mag<br/>取振幅]
    G --> H[低通 1.25 MHz]
    G2 --> H
    H --> I[準位換算<br/>對齊同步門檻]
    I --> J[NTSC decoder_c<br/>同步狀態機]
    J -->|state, X, Y, BW| K[video_stream_converter_c<br/>寫入影像矩陣]
    K --> L[sync_delay<br/>方向鍵調整 V/H]
    L --> M[ffplay / SDL / 錄影]
```

| 檔案 | 負責的工作 |
|---|---|
| [fpv_scanner.sh](../fpv_scanner.sh) | 互動指令、頻道表、各 SDR 的取樣率與增益 |
| [fpv_sdr.py](../fpv_sdr.py) | 建立 SDR source、計算 FM 解調增益 |
| [fpv_am.py](../fpv_am.py) | AM：估計同步與遮沒振幅、換算成解碼器準位 |
| [fpv_detect.py](../fpv_detect.py) | 掃描頻道，判斷是不是類比 FPV |
| [fpv_viewer.py](../fpv_viewer.py) | 解碼 flowgraph、AGC、V/H 微調 |
| [decoder_c_impl.cc](../vendor/gr-ntsc-rc/lib/decoder_c_impl.cc) | 同步狀態機，輸出像素座標與灰階 |
| [video_stream_converter_c_impl.cc](../vendor/gr-ntsc-rc/lib/video_stream_converter_c_impl.cc) | 把像素寫入矩陣，再輸出連續影像 |
| [NTSC_configuration.h](../vendor/gr-ntsc-rc/lib/NTSC_configuration.h) | 準位、時序與狀態代碼 |
| [fpv_display.py](../fpv_display.py) | 切成 frame，送 ffplay、PNG 或 ffmpeg |

各 SDR 的預設觀看取樣率（[fpv_scanner.sh:161](../fpv_scanner.sh#L161)）：bladeRF 18 Msps、USRP/ANTSDR 20 Msps、HackRF 14 Msps、Pluto 8 Msps。

---

## 2. 背景：複合視訊的準位與時序

NTSC 與 PAL 的複合視訊（CVBS）是一個隨時間變化的電壓，同步脈衝比黑色更低：

```text
 白 ─────────────────┐    ┌──────
                     │影像│
 遮沒 ──┐    ┌───────┘    └──┐    ┌──
        │    │ back porch    │    │
 同步 ──└────┘               └────┘
        hsync                hsync
```

不論 FM 或 AM，解調的目標都是**還原這個電壓波形**，後面的解碼器完全相同。差別只在電壓怎麼藏在 IQ 裡：FM 藏在**頻率**，AM 藏在**振幅**。

### 電壓準位

| 位置 | NTSC | PAL |
|---|---:|---:|
| 同步底（sync tip） | −40 IRE（−286 mV） | −300 mV（約 −43 IRE） |
| 遮沒（blanking / back porch） | 0 | 0 |
| 黑 | 7.5 IRE（約 54 mV）[^setup] | 0 |
| 白 | 100 IRE（714 mV） | 700 mV |

[^setup]: 日本的 NTSC 沒有 7.5 IRE 墊高，黑色等於遮沒準位。FPV 攝影機是否有墊高依機種而定。

### 解碼器內部的準位

解碼器不使用 IRE 或 mV，而是一組寫死的數值（[NTSC_configuration.h:19](../vendor/gr-ntsc-rc/lib/NTSC_configuration.h#L19)）。**這組數值是所有解調路徑都必須對齊的共同介面**：

| 名稱 | 值 | 狀態機是否使用 |
|---|---:|---|
| `HORIZONTAL_SYNC_LEVEL` | −0.040 | 否（標稱值） |
| `HORIZONTAL_SYNC_THRESHOLD` | **−0.020** | **是**，低於此值視為同步 |
| `BLACK_LEVEL` | **−0.020** | **是**，對應灰階 0 |
| `BACK_PORCH_LEVEL` | −0.015 | 否（標稱值） |
| `WHITE_LEVEL` | **0.060** | **是**，對應灰階 254 |

灰階 0 與同步門檻是**同一個值**。影像只要暗到低於 −0.020，就可能被當成同步脈衝，這是畫面撕裂或跳動的常見原因。

### 時序

| 區段 | NTSC | PAL |
|---|---:|---:|
| 水平同步 | 4.7 µs | 4.7 µs |
| Back porch | 4.7 µs | 5.7 µs |
| 有效影像 | 52.6 µs | 51.95 µs |
| Front porch | 1.5 µs | 1.65 µs |
| 整行 | 63.5 µs（實際標準約 63.556） | 64.0 µs |
| 每場有效行數 | 240 | 288 |
| 每場略過的垂直遮沒行數 | 21 | 25 |
| 輸出尺寸 | 360 × 240 | 360 × 288 |

PAL 的數值寫在 [decoder_c_impl.cc:65](../vendor/gr-ntsc-rc/lib/decoder_c_impl.cc#L65)。

---

## 3. 掃描：找出 FPV 訊號

`scan` 會執行 `fpv_detect.py`，這個階段不解出影像。

1. **分段擷取頻譜**：`chunk_plan()` 把相近的頻道合成一段，減少換頻次數（[fpv_detect.py:78](../fpv_detect.py#L78)）。每段做 4096 點 FFT 並平均，且只使用取樣率中間的 80%。
2. **計算兩個指標**（[fpv_detect.py:36](../fpv_detect.py#L36)）：
   - **SNR**：頻道中心 10 MHz 內的功率，相對於雜訊底。預設需 ≥ 12 dB（`margin`）。
   - **Peak**：中心 10 MHz 相對於外圍 10–18 MHz 的功率差。需 ≥ 3 dB，用來排除寬頻的 Wi-Fi。
3. **定位中心頻率**：取 SNR 最高的三個候選，用頻譜重心反覆估計（[fpv_detect.py:345](../fpv_detect.py#L345)）。
4. **確認載波**：計算振幅的變異係數 `CV = std(|IQ|) / mean(|IQ|)`，預設需 ≤ 0.8（[fpv_detect.py:69](../fpv_detect.py#L69)）。
   - FM 的振幅理論上固定，CV 很低。程式註解記錄的實測值為 0.3–0.56。
   - Wi-Fi 的 OFDM 振幅變化大，記錄值為 1.2–3.2。
5. **輸出 `HIT <頻道> <頻率>`**，scanner 再以該頻率開啟 viewer。

> [!NOTE]
> - `--help` 說 `auto` 模式會額外使用 NTSC 同步鎖定，但程式實際上把 `auto` 直接改成 `cv`（[fpv_detect.py:510](../fpv_detect.py#L510)）。
> - FM 模式的 `HIT` 輸出**最近頻道的標稱頻率**，不是量到的中心頻率（[fpv_detect.py:654](../fpv_detect.py#L654)）。發射機的頻偏會留到解碼階段，影響見 4.3 節。AM 模式則輸出量到的頻率。
> - AM 模式使用不同的確認方式，見 7.5 節。

---

## 4. FM 解調與準位換算

### 4.1 前處理

**DC blocker**（FM 使用，[fpv_viewer.py:86](../fpv_viewer.py#L86)）去除零中頻接收機在 0 Hz 的突波。UHD 類裝置會略過，bladeRF 走 SoapySDR，所以**會經過**。

**IF offset**（`--if-offset`，預設關閉）刻意把硬體調偏，再用軟體混頻移回來，讓 DC 突波離開載波中心：

```text
硬體調到 f + Δ  →  訊號出現在 −Δ  →  DC blocker 清除 0 Hz  →  乘上 e^(+j2πΔt)  →  訊號回到 0 Hz
```

如果 `|Δ| > 取樣率/2 − video_bw`，程式會不提示就把它設回 0（[fpv_viewer.py:70](../fpv_viewer.py#L70)）。

### 4.2 頻率轉成準位

`quadrature_demod_cf` 計算相鄰取樣的相位差：

$$x[n] = G \cdot \arg\left(s[n]\, s^*[n-1]\right), \qquad G = \frac{f_s}{2\pi \times 106.25\ \text{MHz}} \times C$$

`C` 是 `contrast`，106.25 MHz 來自程式中的 `850000000 / 8`（[fpv_sdr.py:181](../fpv_sdr.py#L181)）。相位差等於 `2π·Δf/fs`，代入後取樣率會抵消：

$$x = C \cdot \frac{\Delta f}{106.25\ \text{MHz}}$$

所以**解調輸出直接代表瞬時頻偏，換取樣率不需要重新校準**。在 C = 1 時，1 MHz 頻偏等於 0.0094。

### 4.3 低通與 DC offset

**低通**（[fpv_viewer.py:81](../fpv_viewer.py#L81)）：截止 1.25 MHz，過渡帶 1.25 MHz。

- 能減少同步邊緣的雜訊，但也限制水平解析度。52.6 µs × 1.25 MHz × 2 ≈ 130 個可分辨的明暗變化，低於輸出的 360 像素。
- 色副載波（NTSC 3.58 MHz、PAL 4.43 MHz）會被濾除，因此輸出**只有灰階**。

**DC offset**（[fpv_viewer.py:44](../fpv_viewer.py#L44)）讓「同步底與 back porch 的中點」剛好落在同步門檻上：

```python
offset = SYNC_THRESHOLD - sync_mid * contrast    # -0.020 - (-0.0273) * C
```

合併後，進入解碼器的值為：

$$v = C\left(\frac{\Delta f}{106.25\ \text{MHz}} + 0.0273\right) - 0.020$$

`contrast` 以同步門檻為支點縮放波形，因此調整時不會移動同步判斷點：

| 解碼器準位 | C = 1.0 對應頻偏 | C = 1.35（預設）對應頻偏 |
|---|---:|---:|
| −0.020（同步門檻 = 灰階 0） | −2.90 MHz | −2.90 MHz |
| 0.060（灰階 254） | +5.60 MHz | +3.40 MHz |
| 整個灰階範圍 | 8.50 MHz | 6.30 MHz |

**頻偏的影響**：程式沒有 AFC。收發兩端的頻率差會變成固定的 DC 偏移，每 1 MHz 約 0.0094 × C，畫面整體變亮或變暗；偏移過大時，同步脈衝會無法跨過門檻。這時可用 `freq <MHz>` 微調，或用 `--sync-mid` 修正。

---

## 5. 同步解碼狀態機

`decoder_c` 逐一處理取樣，每個輸入取樣輸出四個值：`state`、`X`、`Y`、`BW`（[decoder_c_impl.cc:94](../vendor/gr-ntsc-rc/lib/decoder_c_impl.cc#L94)）。

```mermaid
stateDiagram-v2
    IDLE --> HORIZONTAL_SYNC: 向下穿越 -0.020
    HORIZONTAL_SYNC --> BACK_PORCH: 4.7 µs
    BACK_PORCH --> VIDEO: NTSC 4.7 / PAL 5.7 µs
    VIDEO --> FRONT_PORCH: 影像時間結束，行數 +1
    VIDEO --> VERTICAL_SYNC: 前 75% 內向下穿越門檻
    FRONT_PORCH --> HORIZONTAL_SYNC: 向下穿越門檻，或逾時
    VERTICAL_SYNC --> IDLE: 略過垂直遮沒行，行數歸零
```

### 水平同步

- 只有 `IDLE` 與 `FRONT_PORCH` 會等待同步邊緣，其他狀態都靠計數前進。
- `FRONT_PORCH` 逾時後，**即使沒有看到同步脈衝，也會開始下一行**。短暫漏失同步時畫面仍能延續，但也代表純雜訊同樣能讓狀態機一直跑。

### 垂直同步

- 垂直遮沒期間的等化脈衝與垂直同步脈衝，每**半行**出現一次。
- 半行約在行首後 32 µs，此時狀態機正處於 `VIDEO` 的前 75%，因此向下穿越門檻會被判定為垂直同步。
- 接著略過 21 + 1.5 行（NTSC）或 25 + 1.5 行（PAL），行數歸零後等待下一個同步邊緣。
- 副作用是：影像中的暗處或雜訊若在這段時間穿越門檻，也會誤觸發，使該場剩下的畫面錯位。

### 像素計算

$$X = \left\lfloor 360 \cdot \frac{n}{T_{video} f_s} \right\rfloor \qquad Y = \text{目前行數} \qquad BW = \left\lfloor \frac{v + 0.020}{0.080} \times 254 \right\rfloor$$

NTSC 與 PAL 共用同一個狀態機，只有時序與行數不同。因為只處理亮度，PAL 不需要處理色彩相位交替。

---

## 6. 像素重組與顯示

1. **寫入矩陣**：`video_stream_converter_c` 將 `BW` 限制在 5–250，寫入 `d_img_mat[Y][X]`。最外圍幾個像素不寫入，維持初始值 127（[video_stream_converter_c_impl.cc:100](../vendor/gr-ntsc-rc/lib/video_stream_converter_c_impl.cc#L100)）。
2. **連續輸出**：同一個 block 依固定速率循環讀出整個矩陣。讀出與寫入**互不同步**，矩陣中永遠是最近收到的影像。
3. **不做去交錯**：奇數場與偶數場都寫到同樣的 240 或 288 行，每一場視為一張完整畫面。
4. **V/H 微調**：`sync_delay` 延遲輸出串流，1 個取樣等於水平 1 像素，360 個取樣等於垂直 1 行（[fpv_viewer.py:217](../fpv_viewer.py#L217)）。這只移動畫面位置，**不會改善同步判斷**。
5. **顯示**：`frame_sink` 切成 frame 後送到 ffplay；ffplay 來不及時只保留最新的一張（[fpv_display.py:65](../fpv_display.py#L65)）。

### AGC 與 lock 指標

- **AGC** 是軟體控制，HackRF 調整 LNA/VGA，其他裝置調整整體增益，範圍由裝置回報。它量測 `|IQ|²` 的平均值，每 0.4 秒最多調整 10 dB，目標 −20 dBFS，誤差小於 1 dB 時不動作（[fpv_viewer.py:251](../fpv_viewer.py#L251)）。FM 對振幅不敏感，所以這種階梯式調整影響不大；AM 則靠每 20 ms 重新估計準位來抵銷，見 7.4 節。
- **lock** 是 `|state − 1|` 的平均值，換算成 0–100%。README 記錄它在純雜訊下也會到 100%，因此只代表解碼器正在運作，**不能證明有訊號**。AM 模式另外顯示 `am:neg sync` 或 `no-sync`，這是真正量到行同步才會出現的狀態。

---

## 7. AM 訊號的振幅換算

### 7.1 為什麼需要換算

AM 的影像在 IQ 的長度裡：

$$A[n] = |s[n]| = \sqrt{I[n]^2 + Q[n]^2}$$

但 `A` 還不能直接送進解碼器，原因有三個：

1. **沒有絕對單位**：數值隨距離、天線與增益改變，而解碼器的門檻是固定的。
2. **永遠不為負**：解碼器的同步門檻是 −0.020，未換算的 `A` 永遠不會穿越，狀態機會停在 `IDLE`。
3. **極性可能相反**：廣播常用的負極性調變中，同步脈衝的振幅**最大**，白色最小，與解碼器的預期相反。

### 7.2 AM 的標準準位

ITU-R BT.1701-1 Table 1 規定的發射準位（占峰值載波的百分比）：

| 位置 | M（NTSC） | B/G（PAL） | I（PAL） | L（正極性） |
|---|---:|---:|---:|---:|
| 同步 | 100 | 100 | 100 | < 6 |
| 遮沒 | 72.5–77.5 | 75 ± 2.5 | 76 ± 2 | 30 ± 2 |
| 峰值白 | 10–15 | 10–15 | 20 ± 2 | 100 |

這是**廣播電視**的規格。FPV 發射機不一定遵守，極性與調變深度必須用實際的 IQ 錄檔確認。

### 7.3 換算公式

**步驟一：正規化。** 以同步底的振幅為基準，消除距離與增益的影響：

$$m = \frac{A}{A_{sync}}$$

**步驟二：換算成標準電壓。** 負極性，同步 = 1、遮沒 = 0.75：

$$V_{NTSC} = 160\,(0.75 - m)\ \text{IRE} \qquad V_{PAL} = 1200\,(0.75 - m)\ \text{mV}$$

代入 m = 1，得到 −40 IRE 與 −300 mV；代入 m = 0.75，兩者都是 0，與第 2 節的標準相符。

**步驟三：換算成解碼器準位。** 同步對應 −0.040，遮沒對應 −0.015：

$$x = 0.06 - 0.1\,m$$

NTSC 與 PAL 在這一步**使用同一個公式**，因為兩者的同步與遮沒百分比相同，差異只在時序與行數。

**步驟四：對齊同步門檻。** 與 FM 相同，把同步與遮沒的中點移到 −0.020。中點為 −0.0275，因此可沿用 `level_offset(C, -0.0275)`：

$$\boxed{v = C\,(0.0875 - 0.1\,m) - 0.020}$$

C = 1 時的對照：

| 位置 | m | v | 灰階 |
|---|---:|---:|---:|
| 同步底 | 1.000 | −0.0325 | 低於門檻 |
| 同步門檻 | 0.875 | −0.0200 | 0 |
| 遮沒 | 0.750 | −0.0075 | 39 |
| NTSC 黑（7.5 IRE） | 0.703 | −0.0028 | 54 |
| NTSC 白（100 IRE） | 0.125 | 0.0550 | 238 |
| PAL 白（700 mV） | 0.167 | 0.0508 | 224 |

PAL 白的 0.167 是依 300:700 mV 線性推算；若發射機採用 BT.1701 的 10–15%，畫面會再亮一些。

**通用版本。** 若發射機不是標準調變深度，改用實際量到的兩個振幅：

$$x = -0.015 + 0.025 \cdot \frac{A - A_{blank}}{A_{blank} - A_{sync}}$$

分母的正負號會自動處理極性，因此**正、負極性都適用**。之後同樣套用步驟四。

程式使用的就是這個通用版本（`envelope_map()`）。

### 7.4 觀看流程

```text
IQ（硬體調偏 +3 MHz）→ 混頻回 0 Hz → 通道濾波 ±2.5 MHz → |IQ| → 低通 1.25 MHz → ×gain → +offset → decoder_c
                                                                    └→ 每 20 ms 估計 A_sync、A_blank ┘
```

**1. 載波移開 0 Hz。** AM 的載波就在頻道中心，如果直接調到中心，載波會落在 0 Hz，被 DC blocker 或接收機自己的 DC 校正清掉。模擬中，這會讓解碼器完全無法同步。所以 AM 預設把硬體調偏 3 MHz（低取樣率時自動縮小），且**不使用 DC blocker**：0 Hz 的突波此時離載波 3 MHz，會被後面的濾波器移除。

**2. 直接量測同步與遮沒**（`measure_sync()`）。每 20 ms 取一段包絡線：

1. 以第 4 百分位與中位數定出粗略門檻，再用量到的準位修正一次。
2. 找出寬度 3.5–6 µs 的脈衝，這就是水平同步。
3. `A_sync` 取各脈衝中央的中位數；`A_blank` 取脈衝結束後 1.5–2.9 µs（back porch）的中位數。
4. 間隔約為一行（63.8 ± 1.2 µs）的脈衝，數量達到預期的 50% 才算鎖定。

因為 `A_blank` 是量出來的，不需要假設發射機遵守 75% 的規格。

**3. 自動判斷極性。** 兩種極性都試，取行同步較多的一邊，之後每 10 個視窗再檢查一次。畫面中規律的直條紋也可能被誤認為同步，但真正的同步在沒有畫面的遮沒行也存在，所以數量一定較多。可用 `--am-polarity neg` 或 `pos` 固定。

**4. 失去同步時**，先沿用上一次的準位 0.2 秒，之後改用 BT.1701 的標準比例推估。

**5. 先取振幅，再低通。** `|IQ|` 不受載波頻偏影響，所以 AM 不需要 AFC。

**6. 預設 `contrast` 為 1.0。** 準位已對齊解碼器，沿用 FM 的 1.35 會讓亮部過曝。

> 如果改成只估計 `A_sync` 並假設遮沒為 75%，估計值 / 真值必須在 0.857–1.143 之間，否則同步或遮沒會落到門檻的另一側。

### 7.5 掃描流程

FM 用的 CV 檢查不適用於 AM，因此 AM 模式改為同時檢查兩個條件：

| 條件 | AM | FM | 用途 |
|---|---:|---:|---|
| 包絡線中的行同步 ≥ 50% | 97% | 0–81% | 確認是影像訊號 |
| 載波頻率擺動 ≤ 0.8 MHz | 0.01–0.02 MHz | 3.2–9.3 MHz | 排除 FM |

（數值為模擬結果。）只看行同步並不夠：FM 頻偏碰到濾波器邊緣時，頻率變化會轉成振幅變化，看起來就像 AM。

掃描時的調諧頻率也會避開頻道中心，以免 AM 載波被 DC blocker 清掉。

### 7.6 使用方式

```text
> am            切換到 AM（也可以用 demod am）
> pal           若攝影機是 PAL
> scan          或用 freq 1280 直接指定頻率
> fm            切回 FM
```

啟動時指定可用 `./fpv_scanner.sh --demod am` 或 `FPV_DEMOD=am`。指定極性：`export FPV_VIEW_EXTRA="--am-polarity pos"`。

---

## 8. 現有程式碼的限制

| 限制 | 影響 |
|---|---|
| 不會自動分辨 AM 與 FM | 必須手動切換；掃描一次只找一種調變 |
| AM 沒有聲音載波濾波 | 若發射機在 ±2.5 MHz 內放了聲音副載波，可能干擾畫面 |
| FM 沒有 AFC | 頻偏會變成亮度偏移，嚴重時失去同步 |
| FM 沒有 de-emphasis | 若發射端有預加重，高頻細節會被放大 |
| 固定門檻，沒有同步 PLL | 弱訊號時容易撕裂 |
| 只有灰階、不去交錯 | 沒有色彩，垂直解析度為單場 |
| 降取樣倍率被截成整數 | 例如 18 Msps 時 3.47 → 3，矩陣輸出約 69 fps，而不是 60 |
| 錄影固定標示為 30 fps | 上述每張 frame 都會寫入檔案，18 Msps NTSC 的錄影會慢放約 2.3 倍（由程式碼推得，未實際錄影） |
| CaribouLite 的 4 Msps | 倍率 0.77 被截成 0，converter 拋出 `ValueError`（已確認），viewer 無法啟動 |

---

## 9. 參數與除錯對照

| 現象 | 對應階段 | 調整方式 |
|---|---|---|
| AM 模式顯示 `no-sync` | 找不到行同步 | 確認頻率與天線；確認訊號真的是 AM |
| AM 畫面黑白顛倒 | 極性判斷錯誤 | `--am-polarity neg` 或 `pos` |
| 掃不到已知訊號 | 掃描 SNR | `margin 8` |
| 畫面灰白、對比低 | FM 頻偏小於預期 | 提高 `contrast` |
| 亮部過曝，或只有部分畫面 | 超出灰階範圍 | 降低 `contrast` |
| 整體偏亮或偏暗 | 載波頻偏 | `freq <MHz>` 微調 |
| 橫向撕裂 | 同步邊緣雜訊 | 改善天線、`agc -14` |
| 畫面被黑條分成兩半 | V 相位 | 方向鍵 ↑ / ↓ |
| 中央有直線或糊影 | DC 突波 | `export FPV_VIEW_EXTRA="--if-offset 3e6"` |
| 畫面持續滾動 | NTSC / PAL 設錯 | `pal` 或 `ntsc` |

---

## 10. 驗證方式與資料來源

**既有測試**（GNU Radio 3.10.1.1，實際編譯 `vendor/gr-ntsc-rc`）：`test_pal_decode.py`、`test_sync_tuner.py`，以及 `test_viewer_loopback.py` 的 NTSC、PAL 兩個案例皆通過。

**AM 測試**（[test_am_decode.py](../tests/test_am_decode.py)）：依第 2 節的準位與時序產生複合視訊（含等化脈衝與垂直同步），調變成 IQ 後代替硬體，執行真正的 viewer 與 detector。

| 觀看測試（與原始畫面的相關係數） | 結果 |
|---|---:|
| 負極性，NTSC / PAL | 0.997 / 0.997 |
| 正極性，NTSC / PAL | 0.997 / 0.997 |
| 調變深度較淺（遮沒 85%） | 0.996 |
| 載波偏移 1 MHz，加上 DC 突波 | 0.997 |
| 執行中訊號突降 10 dB | 0.997 |
| SNR 15 dB（全頻寬） | 0.987 |
| 18 Msps（bladeRF）/ 8 Msps（Pluto） | 0.997 / 0.996 |

掃描測試共 8 個案例：AM 能找到並回報正確頻率，FM 會被拒絕，且 FM 模式仍能找到 FM。

```bash
python3 tests/test_am_decode.py          # 或加上 levels / viewer / detect 只跑一部分
```

**AGC 測試**（[test_agc.py](../tests/test_agc.py)）：各裝置的增益介面、收斂與上下限。另以模擬的 SoapySDR bladeRF 驅動確認 viewer 能啟動，並收斂到 −20 dBFS。

**尚未驗證**：沒有使用真實的 AM 發射機、錄檔或 SDR 硬體。

**資料來源**

- [ITU-R BT.1701-1](https://www.itu.int/dms_pubrec/itu-r/rec/bt/R-REC-BT.1701-1-200508-I!!PDF-E.pdf)：AM 發射準位
- [ITU-R BT.470-6](https://www.itu.int/dms_pubrec/itu-r/rec/bt/R-REC-BT.470-6-199811-S!!PDF-E.pdf)：NTSC / PAL 基頻特性
- [NI：Video Levels](https://ni.com/docs/ja-JP/bundle/ni-fgen/page/video-levels.html)、[IRE (unit)](https://en.wikipedia.org/wiki/IRE_(unit))：IRE 與 mV 換算
- [VENDORED.md](../vendor/gr-ntsc-rc/VENDORED.md)：解碼器來源與 PAL 修改
