# F3GA — Fixed-Function 3D Graphics Accelerator

A complete 3D graphics pipeline written in Verilog, with **no CPU**. It runs on a
**Digilent Nexys A7-100T** (Artix-7 `xc7a100tcsg324-1`), takes 3D triangles from
memory, and draws them with depth (z-buffer) to a **300 × 400** picture on a VGA
monitor.

On top of this one pipeline there are three playable demos:

| Demo | Top module | Folder | In one line |
|---|---|---|---|
| Cube game | `game_top` | `game_files/` | Spin, move and zoom a cube with buttons or by tilting the board; double-buffered at 60 FPS |
| City navigation | `nav_top` | `navigation_top_files/` | Walk freely around a 96 m × 96 m 3D city, with a mini-map and compass |
| Table tennis | `tt_top` | `tt_game_top_files/` | A two-player table-tennis game with moving rackets and ball, scores and sound |

> **"Fixed-function"** means the hardware always does the same fixed steps
> (transform → project → rasterize → depth test). It is not programmable like a
> modern GPU's shaders; the "program" is the vertex data and the 4×4 matrix.

---

## Contents

1. [Folder layout](#1-folder-layout)
2. [The pipeline](#2-the-pipeline)
   - 2.1 [Big picture](#21-big-picture)
   - 2.2 [Number formats](#22-number-formats)
   - 2.3 [Stage by stage](#23-stage-by-stage)
   - 2.4 [How the stages talk: valid / ready](#24-how-the-stages-talk-valid--ready)
   - 2.5 [Latency and throughput](#25-latency-and-throughput)
   - 2.6 [Critical paths and how they were fixed](#26-critical-paths-and-how-they-were-fixed)
   - 2.7 [Resource utilisation](#27-resource-utilisation)
   - 2.8 [Clock domains](#28-clock-domains)
   - 2.9 [Optional features (parameters)](#29-optional-features-parameters)
3. [Demo 1 — Cube game](#3-demo-1--cube-game-game_top)
4. [Demo 2 — City navigation](#4-demo-2--city-navigation-nav_top)
5. [Demo 3 — Table tennis](#5-demo-3--table-tennis-tt_top)
6. [Building a demo in Vivado](#6-building-a-demo-in-vivado)
7. [Glossary](#7-glossary)

---

## 1. Folder layout

```
hardware_pipeline/
├── hardware_pipeline.v          top of the pipeline (wires the 7 stages together)
├── vertex_memory.v              1) vertex store (BRAM)
├── matrix_memory.v              1) 4x4 matrix store (16 registers)
├── transform_engine.v           2) vertex x matrix
├── projected_engine.v           3) divide by W, map to the screen  (module projection_engine)
├── triangle_setup_unit_bbox.v   4) bounding box, edge equations, depth plane  (module triangle_setup_unit_debug)
├── rasterizer.v                 5) walks the box, finds pixels inside the triangle
├── z_f_buffer.v                 6) depth test + framebuffer (single or double buffer)
├── vga_controller.v             7) 640x480@60 Hz VGA timing, shows the 300x400 picture
│
├── game_files/                  Demo 1: cube game (game_top)
├── navigation_top_files/        Demo 2: city navigation (nav_top)
└── tt_game_top_files/           Demo 3: table tennis (tt_top)
```

The memory files (`vertices.mem`, `matrix.mem`, `recip_lut_q1_17.mem`,
`palette.mem` and the per-demo data) are kept in the separate **`Hlab/mem_files`**
folder, with one subfolder per demo.

---

## 2. The pipeline

### 2.1 Big picture

```
                    render clock 100 MHz                                         │  pixel clock 25.175 MHz
                                                                                 │
 ┌───────────────┐                                                               │
 │ vertex_memory │─┐  one vertex                                                 │
 └───────────────┘ │  {X,Y,Z,W,colour}                                           │
 ┌───────────────┐ ├─►┌──────────────┐  ┌──────────────┐  ┌──────────────┐       │
 │ matrix_memory │─┘  │  transform   │─►│  projection  │─►│ triangle     │       │
 └───────────────┘    │  engine      │  │  engine      │  │ setup unit   │       │
                      │ M × v        │  │ ÷W, viewport │  │ box, edges,  │       │
                      └──────────────┘  │ 3 → triangle │  │ depth plane  │       │
                                        └──────────────┘  └──────┬───────┘       │
                                                                 ▼               │
                                        ┌──────────────┐  ┌──────────────┐       │   ┌──────────────┐
                                        │  z_f_buffer  │◄─│  rasterizer  │       │   │     VGA      │
                                        │ depth test,  │  │ 1 pixel per  │       │   │  controller  │──► monitor
                                        │ write colour │  │ clock        │       │   │  640×480@60  │
                                        │      framebuffer (BRAM) ─────────────────►│              │
                                        └──────────────┘  └──────────────┘       │   └──────────────┘
```

Every stage passes its result to the next. The left part (vertex fetch up to the
framebuffer write) runs on the **100 MHz render clock**. The framebuffer is
**dual-clock** block RAM, so the VGA side reads it on the **25.175 MHz pixel
clock** at the same time.

**Inputs of the pipeline**

| Signal | Meaning |
|---|---|
| `clk` | 100 MHz render clock |
| `clk_vga` | 25 MHz (25.175 MHz from the MMCM in the demos) pixel clock |
| `rst_n` | active-low reset for everything |
| `rst_render_n` | active-low reset for the **render side only**. Pulsing it low clears the z-buffer and framebuffer and draws the model again, while the VGA output keeps running. This is how every demo draws a new frame. |
| `mat_we / mat_addr / mat_data` | write a new matrix (only while `rst_render_n = 0`) |
| `render_done` (output) | goes high when the picture is finished and the pipeline has been idle for 64 clocks |

**Memory files**

| File | Loaded into | Contents |
|---|---|---|
| `vertices.mem` | `vertex_memory` | one 144-bit word per vertex, 3 vertices per triangle |
| `matrix.mem` | `matrix_memory` | 16 × 32-bit Q24.8 words, **M33 first … M00 last** |
| `recip_lut_q1_17.mem` | `triangle_setup_unit` | 1024 × 18-bit reciprocal table (1/x) |
| `palette.mem` | `z_f_buffer` | 16 RGB444 colours (only in double-buffer mode) |

### 2.2 Number formats

The pipeline uses **fixed-point** numbers instead of floating point (much smaller
and faster in hardware). `Qa.b` means *a* integer bits and *b* fraction bits;
for example Q24.8 stores 1.0 as 256.

| Where | Value | Format |
|---|---|---|
| Vertex in memory | X, Y, Z, W | 4 × 32-bit signed **Q24.8** + 16-bit **RGB565** colour = 144 bits |
| Matrix | 16 elements | 32-bit signed **Q24.8** |
| After projection | screen x (0…300), y (0…400) | **Q24.8** |
| After projection | depth z = Z/W | **Q16.16** |
| Triangle setup | edge A, B / edge C | Q24.8 / 34-bit Q18.16 |
| Triangle setup | depth plane zA, zB, zC | **Q14.18** |
| Rasterizer → z-buffer | pixel depth | 16-bit signed **Q6.9** (smaller = nearer) |
| Framebuffer | colour | **RGB444** (single buffer) or a **4-bit palette index** (double buffer) |
| VGA pins | colour | RGB444 (4 bits each) |

The depth path was widened on 2026-10-22 (Q24.8 → Q16.16 → Q14.18 → Q6.9)
because the old version rounded depth slopes so much that faces could poke
through each other.

### 2.3 Stage by stage

#### 1) `vertex_memory` and `matrix_memory`

- **vertex_memory**: a block RAM of `VERTEX_DEPTH` × 144 bits, loaded from
  `vertices.mem` with `$readmemh` when the FPGA is programmed. The read takes
  **2 clocks** (the second register is the BRAM's own output register,
  added to fix timing; see §2.6). An optional write port lets a demo change
  vertices between frames (used by table tennis to move the rackets and ball).
- **matrix_memory**: 16 separate 32-bit registers, **not** BRAM, because the
  transform engine needs all 16 numbers in the same clock. They are joined into
  one 512-bit bus. It has a write port so the demos can load a new camera matrix
  every frame.
- **Vertex fetch FSM** (inside `hardware_pipeline.v`): `ISSUE → WAIT → SEND`.
  It asks for a vertex, waits for the 2-clock read, then holds it until the
  transform engine accepts it. **One vertex every 3 clocks** at best.

#### 2) `transform_engine` — multiply the vertex by the matrix

Computes `[X' Y' Z' W'] = M × [X Y Z W]`, i.e. 16 multiplies and 12 adds, with
**saturation** (if a result is too big it is clamped to the largest value
instead of wrapping around to a wrong sign).

| Stage | Work |
|---|---|
| S0 | register the vertex and the 16 matrix words (DSP input registers) |
| S1 | 16 × (32 × 32) multiplies |
| S2 | second product register (lets the multi-DSP multiply finish inside the DSP pipeline) |
| S3 | saturating truncate (64 → 32 bits) + first add level |
| S4 | second add level → output |

**Latency 5 clocks, 1 vertex per clock.** The colour is carried along unchanged.

#### 3) `projection_engine` (`projected_engine.v`) — divide by W and map to the screen

Dividing is slow in hardware, so it **multiplies by 1/W** instead:

1. Find the leading 1 of W, so `W = 2^p × m` with 1 ≤ m < 2.
2. Look up `R = 1/m` in a 1024-entry table (Q1.17).
3. `X/W = (X × R) >> (p + 9)`, the same for Y; `Z/W` keeps more fraction bits (Q16.16).
4. Viewport: `x = (x_ndc + 1) × 150`, `y = (1 − y_ndc) × 200`. The ×150 and ×200
   are done with shifts and adds (150 = 128+16+4+2, 200 = 128+64+8).
5. A **packer** collects 3 vertices and outputs one triangle.

If W ≤ 0 (the vertex is at or behind the camera; there is no clipper), x and y
are forced to the maximum value so the next stage throws the triangle away instead
of drawing a mirrored mess.

**Latency 8 stages + packer, 1 vertex per clock.**

#### 4) `triangle_setup_unit_debug` (`triangle_setup_unit_bbox.v`) — prepare the triangle

For each triangle it computes:

- the **bounding box** (the smallest pixel rectangle around the triangle), clamped
  to the screen;
- three **edge equations** `E(x,y) = A·x + B·y + C`; a pixel is inside the
  triangle when all three are ≥ 0;
- a **depth plane** `z(x,y) = zA·x + zB·y + zC`, so the depth of any pixel is two
  multiply-adds away;
- flags: `degenerate` (zero area), `orient_neg` (which way the triangle faces),
  overflow flags.

The plane needs a division by the triangle's area (the determinant D). It uses
the same "leading 1 + reciprocal table" trick as projection, plus **one
Newton–Raphson step** that makes 1/D about 64× more accurate
(`r1 = r0 × (2 − m × r0)`).

This unit is pipelined into **15 register stages + 4 Newton–Raphson stages**.
Each stage holds at most one multiply, one shifter or one adder chain.
**Latency 18 clocks, 1 triangle per clock.**

Between setup and the rasterizer, `hardware_pipeline.v` **drops** a triangle if it
is degenerate, has a depth overflow, or faces away from the camera (**back-face
culling**, `CULL_MODE`). A dropped triangle costs no rasterizer time. For a
closed object such as the cube, this removes about half of all triangles.

#### 5) `rasterizer` — find the pixels

Walks the bounding box row by row, **one pixel per clock**, testing the pixel's
centre `(x+0.5, y+0.5)`:

- Edge and depth values are **updated by adding** (a step right adds A, a new row
  adds B), so there are no multiplies in the inner loop. Multiplies are only used
  once per triangle, to get the starting values.
- All accumulators are kept at 2× scale so the half-pixel offset stays exact.
- A pixel is sent to the z-buffer only if it is inside all three edges.
- If the z-buffer is busy (clearing), the rasterizer waits.

States: `IDLE → INIT_A → INIT_B → SCAN (one clock per box pixel) → DRAIN → FINISH`.
**Cost per triangle ≈ (box width × box height) + 5 clocks.**

#### 6) `z_f_buffer` — depth test and framebuffer

Two 120 000-entry block RAMs (300 × 400): the **z-buffer** (16-bit depth per pixel)
and the **framebuffer** (colour).

- **Fast clear**: after `rst_render_n` it writes "far" (+32767) to every depth and
  the background colour to every pixel, one per clock: **120 000 clocks = 1.2 ms**.
- **3-stage pipeline** for each incoming pixel:
  - S1: address = y × 300 + x, convert RGB565 → RGB444 (or to a palette index)
  - S2: read the old depth from BRAM
  - S3: if new depth < old depth → write depth and colour
- **Forwarding (bypass)**: if two pixels in a row hit the same address, the second
  one would read a depth that has not been written yet (a *read-after-write
  hazard*). The unit compares against the pixels still in stage 3 and stage 4 and
  uses their depth instead, so back-to-back pixels never break the depth test.
  This is the same idea as forwarding in a CPU pipeline.
- **Read port** for VGA on the pixel clock, 1-clock latency.

Modes (parameters, see §2.9): single RGB444 buffer, two-colour background clear,
or **double buffering** with two 4-bit palette-index buffers.

#### 7) `vga_controller` — show the picture

Standard **640 × 480 @ 60 Hz** timing (800 × 525 clocks per frame, negative
sync pulses). The 300 × 400 picture is centred at column 170, line 40; outside it
the screen is black. Sync and blanking are delayed to line up with the
framebuffer read, so the whole picture is simply shifted by 2 pixel clocks.
Nothing is shown until the framebuffer reports a picture is ready (`fb_ready`,
passed across clocks with a 2-flip-flop synchroniser).

### 2.4 How the stages talk: valid / ready

Each link uses a **valid / ready handshake**: the sender raises `valid` when it
has data, the receiver raises `ready` when it can take it, and data moves only
when both are 1. If a later stage is busy, `ready` goes low and every earlier
stage **freezes** (a *global stall*). Nothing is lost and nothing needs a FIFO.

The rasterizer is the slowest stage (one pixel per clock, many pixels per
triangle), so in practice **the rasterizer sets the speed** and the front stages
spend most of their time stalled, waiting for it.

### 2.5 Latency and throughput

All numbers are in render clocks (10 ns each), worked out from the RTL.

| Stage | Latency | Throughput |
|---|---|---|
| Vertex fetch (ISSUE/WAIT/SEND) | 3 | 1 vertex / 3 clocks |
| Transform engine | 5 | 1 vertex / clock |
| Projection engine (+ packer) | 8 + 1 | 1 vertex / clock |
| Triangle setup (`RECIP_NR = 1`) | 18 | 1 triangle / clock |
| Rasterizer | ~4 to the first pixel | 1 box pixel / clock |
| Z/F buffer | 3 to the write | 1 pixel / clock |
| VGA (read + output register) | 2 pixel clocks | 1 pixel / pixel clock |

- **First pixel of the first triangle**: about **45–50 clocks (~0.5 µs)** after the
  first vertex is read (the third vertex arrives about 8 clocks in, then
  5 + 9 + 18 + 4 + 3).
- **Front end**: one triangle every 9 clocks (limited by the 3-clock vertex fetch).
  This is faster than the rasterizer for any triangle whose box is bigger than
  about 3 × 3 pixels, so the front end is never the bottleneck.
- **Time for one frame** ≈ **1.2 ms clear** + Σ (box area + 5) over visible
  triangles + 64 clocks for `render_done`.
- **Frame budget**: one VGA frame is 800 × 525 / 25.175 MHz = **16.7 ms**, so a
  frame can use up to about **1.5 million rasterizer clocks**.

Example from the cube game's 7-segment display (`d 60 1.392`): a cube frame takes
about **1.39 ms**, and 1.2 ms of that is the clear. That is why the single-buffer
demo mode can reach roughly **700 FPS** (`S 712 1.388`).

### 2.6 Critical paths and how they were fixed

The **critical path** is the slowest chain of logic between two registers. At
100 MHz it must take less than 10 ns. Each fix below adds a register in the middle
of a long chain (more latency, same throughput), and every output stayed
**bit-identical** to the version before the fix.

| Where | What was too slow | Fix |
|---|---|---|
| `vertex_memory` → `transform_engine` | BRAM clock-to-out (~2.5 ns) + routing + 32 × 32 multiply in one cycle; failed once the RAM grew to 4096 × 144 (16 RAMB36) | Use the BRAM output register (2-clock read) |
| `transform_engine` | input → 32 × 32 multiply → register in one cycle (~8.9 ns of DSP + carry). Slack: +0.185 ns (cube), **−3.1 ns** (4096-vertex picture) | 3 → 5 stages: register inputs, two product registers (S0–S2) |
| `projection_engine` stage 4 | 52-bit round-add + variable shift + saturate | split into 2 cycles (add, then shift + saturate) |
| `projection_engine` stage 5 | 64-bit multiply by 150 / 200 + saturate (up to **−1.27 ns**) | 3 cycles: offset + range check, shift-add partial products, final sum + saturate |
| `triangle_setup` (rev A) | 4 stages; the last one chained a 53 × 18 multiply, 80-bit negate, 80-bit shifter, round/saturate, a 32 × 18 multiply and a 3-input 51-bit add: several times longer than 10 ns | rev B: 15 stages, at most one multiply **or** shifter **or** carry chain each |
| `triangle_setup` S3M | negate + leading-one detect + normalise before the BRAM address (**−0.70 ns**) | negate registered separately |
| `triangle_setup` S5S | 19-bit negate in front of the DSP (**−0.06 ns**) | signed reciprocal registered |
| `triangle_setup` S6M, S9M | negate + 72-bit shift; 3-term sum + abs + round + negate | each split with a register |
| `z_f_buffer` memories | arrays with an async reset could not become block RAM | clear and pixel writes merged into one write port, no reset on the memory block |

**Paths that are still the tightest** (from reading the code; check them in the
Vivado timing report):

- the **ready chain** from the rasterizer back through setup to projection is
  combinational (`in_ready` follows `out_ready`); the setup unit's comments
  suggest a 2-entry skid buffer if it ever fails;
- **rasterizer `INIT_B`**: a 5-input 48-bit add (`row + 2·a·xmin + 2·b·ymin`);
- the **leading-one detect + barrel shift** in front of the projection stage-1
  registers and setup S4;
- **z_f_buffer stage 1** (`y × 300 + x`) and the forwarding compare in stage 3.

Goal for every build: **no negative slack** at 100 MHz / 25.175 MHz after
implementation (WNS ≥ 0 in Vivado's timing summary).

### 2.7 Resource utilisation

> **Where these numbers come from:** each pipeline module was synthesized on its
> own for Xilinx 7-series with the open-source **Yosys** tool (`synth_xilinx`).
> They are **estimates** to show where the hardware goes. Vivado's own report
> (`report_utilization` after implementation) is the final word and is usually a
> bit lower for LUTs. Paste your Vivado numbers here if you have them.

**Per module** (render pipeline only, no demo logic):

| Module | LUTs | Flip-flops | DSP48E1 | Block RAM (RAMB36) | Main users |
|---|---:|---:|---:|---:|---|
| `vertex_memory` (64 × 144) | – | – | – | ~2 | 144-bit words (4096 deep in navigation = 16) |
| `matrix_memory` | small | 512 | – | – | 16 × 32-bit registers |
| `transform_engine` | ~2 000 | ~2 200 | **64** | – | 16 × (32 × 32) multiplies, 4 DSPs each |
| `projection_engine` | ~1 460 | ~950 (+60 SRL) | 12 | 0.5 (1 RAMB18) | 3 × (32 × 19) multiplies, reciprocal ROM |
| `triangle_setup_unit` | ~2 650 | ~1 680 (+430 SRL) | 40 | 0.5 (1 RAMB18) | determinant, plane, Newton–Raphson, 72-bit shifters; reciprocal LUT |
| `rasterizer` | ~1 780 | ~1 020 | 16 | – | 4 planes × 48-bit accumulators, 8 start-value multiplies |
| `z_f_buffer`, single buffer | ~300 | ~170 | 2 | **105** | z-buffer (~57) + RGB444 framebuffer (48) |
| `z_f_buffer`, double buffer | ~400 | ~190 | 2 | **90** | z-buffer (~58) + 2 × 4-bit index buffers (32) |
| `vga_controller` | ~50 | ~40 | – | – | counters |

(SRL = shift-register LUTs, used for the long delay lines that carry data alongside
the maths.)

**Whole pipeline on the xc7a100t** (cube game, double buffer, 64 vertices):

| Resource | Used (approx.) | Available | % |
|---|---:|---:|---:|
| LUTs | ~8 500 | 63 400 | ~13 % |
| Flip-flops | ~7 000 | 126 800 | ~6 % |
| DSP48E1 | ~134 | 240 | **~56 %** |
| Block RAM (RAMB36) | ~93 | 135 | **~69 %** |

What this shows:

- **Block RAM is the limit.** The 300 × 400 z-buffer and framebuffer alone take 90–105
  of the 135 blocks. That is why the picture is 300 × 400 rather than 640 × 480
  (a full 640 × 480 z-buffer alone would need ~140 blocks, more than the chip has), and why
  double buffering stores 4-bit palette indexes instead of 12-bit colours.
  - Single buffer (table tennis): ~105 + vertices + scene ROMs ≈ **80–85 %**.
  - Navigation: ~90 + **16** for 4096 vertices + its ROMs ≈ **80–85 %**.
- **DSPs are next:** the transform engine alone uses 64 (half of the pipeline's
  DSPs) because it does all 16 multiplies in parallel at full 32-bit width.
- **Logic is small:** LUTs and flip-flops stay well under 20 %, which leaves plenty
  of room for the demo logic (game rules, overlays, sound, SPI).

### 2.8 Clock domains

- One **MMCM** (clock generator) in each demo top makes both clocks from the 100 MHz
  board oscillator: VCO = 100 × 9 = 900 MHz; ÷ 9 = **100 MHz** render clock,
  ÷ 35.75 = **25.175 MHz** pixel clock (the exact VGA standard).
- The two clocks are declared **asynchronous** in the XDC
  (`set_clock_groups -asynchronous`), so Vivado does not time paths between them.
  Every crossing is made safe in the RTL instead:
  - single bits (resets, `fb_ready`, swap requests): **2-flip-flop synchronisers**
    marked `ASYNC_REG`;
  - events: a **toggle handshake** (a level flips; the other side detects the
    change), so a fast pulse can never be missed by the slower clock;
  - wide buses (camera pose, game state): written, then announced with a toggle,
    and **held stable for a whole frame**, so they are read only when they are not
    changing;
  - pixels: the **dual-clock block RAM** of the framebuffer.
- **Resets**: asynchronous assert, synchronous release, one synchroniser per clock
  domain.

### 2.9 Optional features (parameters)

All of these default to "off", so the basic pipeline behaves exactly as before.

| Parameter | Default | What it does | Used by |
|---|---|---|---|
| `NUM_VERTICES`, `VERTEX_DEPTH` | 36, 64 | size of the model | all |
| `LOOP_RENDER` | 0 | 1 = keep re-sending the model forever | — |
| `CULL_MODE` | 1 | 0 off, 1 drop clockwise-on-screen triangles, 2 the opposite | all |
| `Z_FRAC_OUT` | 9 | fraction bits of pixel depth (Q6.9) | all |
| `DOUBLE_BUF` | 0 | 1 = two framebuffers of 4-bit palette indexes (`draw_buf`, `show_buf`, `pal_*` ports) | cube, navigation |
| `INDEX_W`, `PALETTE_FILE` | 4, `palette.mem` | 16-colour palette for double buffering | cube, navigation |
| `CLEAR_COLOR_TOP / _BOTTOM`, `CLEAR_SPLIT_Y` | black, 0 | two-colour clear (sky / floor) at no rasterizer cost | table tennis |
| `VTX_WRITE_EN` | 0 | enables the vertex write port (`vtx_we/addr/data`) | table tennis |
| `DISCARD_BEHIND` (`hardware_pipeline_nav` only) | 0 | drop triangles with a vertex at or behind the eye | navigation |
| `RECIP_NR` (setup unit) | 1 | Newton–Raphson refinement of 1/D (+4 clocks, +2 DSP) | all |

`stat_pixel` (output) pulses for every pixel handed to the z-buffer and is used for
the "pixels per frame" counter.

**Double buffering** (`DOUBLE_BUF = 1`): with one framebuffer, the monitor would
show the picture while it is being cleared and redrawn (black flashes and
*tearing*: half old, half new frame). With two buffers the pipeline draws into the
hidden "back" buffer while the monitor shows the "front" one, and they swap only
during **vertical blanking** (the short time between two VGA frames). To fit two
300 × 400 buffers in block RAM, each pixel stores a **4-bit palette index** instead
of a 12-bit colour (2 × 120 000 × 4 bits ≈ 32 RAMB36, instead of 48 for one
RGB444 buffer). A colour that is not in the palette becomes the last entry.

---

## 3. Demo 1 — Cube game (`game_top`)

**What you see:** the 6-coloured cube, live. You can rotate it, move it, zoom
in and out, let it spin on its own, change the colour theme, or steer it by
**tilting the board** (on-board accelerometer). The 7-segment display shows
the frame rate and the render time.

### Controls

| Input | Action |
|---|---|
| BTNL / BTNR | turn left / right |
| BTNU / BTND | tip up / down (rotate mode) · move (move mode) · closer / farther (zoom mode) |
| BTNC | back to the start view |
| SW0 | auto-spin |
| SW1 / SW2 | move mode / zoom mode (SW2 wins) |
| SW4:SW3 | speed ×1, ×2, ×4, ×8 |
| SW7:SW5 | colour theme (original, rotated channels, negative, grey, amber, green CRT, ice blue) |
| SW10 | 7-segment page: `d 60 1.392` (mode, FPS, render ms) or `P 23456` (pixels per frame) |
| SW11 | **up = single-buffer demo**: draws straight to the screen as fast as possible, so you *see* clearing and tearing. Down = double buffer (normal). |
| SW12–SW15 | tilt control: swap X/Y, reverse roll, reverse pitch, tilt on |
| CPU_RESETN | full reset |

### How it works

```
 buttons ─► btn_debounce ─┐
 switches ────────────────┼─► game_ctrl ─► matrix_builder ─► matrix_memory port
 ADXL362 ─► adxl362_reader┘   (yaw, pitch,   (4x4 MVP,         │
                               x, y, zoom)    6 clocks)         ▼
                                                     hardware_pipeline (DOUBLE_BUF=1)
                                                                │
                      buffer_swap ◄── render_done ──────────────┤
                      (swap at vsync)  ── show_buf / draw_buf ──►│
                                                                ▼
                                   color_theme ─► VGA pins       perf_monitor ─► seg7_driver
```

**Frame loop** (render clock):

1. Wait for the next VGA frame tick (60 per second). In single-buffer mode, start at once.
2. `game_ctrl` updates the cube state from buttons, switches and tilt. This happens
   only on a VGA frame tick, so the game speed is the same in both modes.
3. `matrix_builder` builds the model-view-projection matrix: **6 clocks**.
4. Hold the render side in reset, write the 16 matrix words, release reset →
   clear + draw into the back buffer.
5. Wait for `render_done`.
6. Ask `buffer_swap` to show the new frame at the next vsync; wait for `swap_done`.

**Modules**

| Module | Job |
|---|---|
| `game_top.v` | board top: MMCM, frame loop FSM, LEDs |
| `game_ctrl.v` | cube state (yaw, pitch in 1/1024 turns; x, y, distance in Q8.8), speeds, move limits that keep the cube on screen |
| `matrix_builder.v` | `R = Rz(roll)·Rx(pitch)·Ry(yaw)`, then camera translate and perspective (60° FOV, near 4, far 10). Every multiply is ≤ 16 × 16 (one DSP), one per stage. |
| `adxl362_reader.v` | SPI master (1 MHz) for the ADXL362 accelerometer: soft reset, measure mode, checks the chip ID, reads X/Y/Z (in mg) 100 times per second |
| `btn_debounce.v` | 2-FF synchroniser + 10 ms stability filter |
| `buffer_swap.v` | toggle handshake across clocks; flips `show_buf` only at the start of vsync |
| `color_theme.v` | recolours the finished picture on its way to the pins (1 register, syncs delayed the same) |
| `perf_monitor.v` | hardware counters for FPS, render time (µs) and pixels per frame, counted directly in BCD so no binary-to-decimal converter is needed |
| `seg7_driver.v` | multiplexes the 8 digits, 1.3 ms each |

**Numbers:** 36 vertices = 12 triangles; back-face culling keeps the 6 facing the
camera. Render time is about **1.4 ms** per frame (the 1.2 ms clear plus about
0.2 ms of drawing), so the picture is shown at a steady **60 FPS** with double
buffering, or several hundred FPS in the single-buffer demo.

---

## 4. Demo 2 — City navigation (`nav_top`)

**What you see:** a first-person walk through a small city (buildings and trees,
96 m × 96 m), like walking in Google Street View, at 60 FPS. The sky and ground are
painted behind the 3D scene, and there is a mini-map on the right.

### Controls

| Input | Action |
|---|---|
| BTNU / BTND | walk forward / back (hold) |
| BTNL / BTNR | turn left / right (SW1 up: step sideways) |
| BTNC | snap to the nearest N / E / S / W |
| SW0 | run (2× speed and turn rate) |
| SW14 | hide the mini-map |
| SW15 | LED page: compass, or map position + look direction + bump |
| CPU_RESETN | back to the start |

7-segment display: `XX-ZZ.HHH` = position x, z in metres and heading in degrees.
RGB LED16: green walking, blue turning, red bumped into a wall.

### How it works

```
 buttons ─► btn_debounce ─► nav_camera ──matrix──► hardware_pipeline_nav ─► nav_overlay ─► VGA pins
                            (pose, walls,          (DOUBLE_BUF=1,          (sky, ground,
                             ~50 clocks)            DISCARD_BEHIND=1)       mini-map)
                                 │                        │                     ▲
                                 └── pose of the shown picture ── buffer_swap ──┘
```

**Frame loop:** wait for the frame tick → `nav_camera` moves / turns / checks walls
and builds the matrix (~50 clocks) → **if nothing changed, skip the render** (the
picture on screen is still correct) → otherwise render into the back buffer → swap at
the next vsync.

**Modules**

| Module | Job |
|---|---|
| `nav_top.v` | board top, frame loop, LEDs, 7-segment |
| `nav_camera.v` | position (1/4096 m) and heading (256 steps = 1.4° each). Each step: `dx = step·sin`, `dz = −step·cos` (table `nav_trig.mem`). **Wall sliding**: the x part and the z part of the step are tested separately against the walkable-cell map (`nav_map.mem`, 48 × 48 cells of 2 m), checking all 4 corners of a 2 m player square. **Matrix**: the rotation + projection part for each of the 256 headings is precomputed in `nav_rot.mem`; only the position column is computed: `m[r][3] = rom[r][3] − (m[r][0]·x + m[r][2]·z) >> 8`. This gives smooth movement and ~1.4° turns without storing a matrix for every position. |
| `nav_overlay.v` | paints **sky** (4-band gradient) and **ground** behind the 3D scene, plus the **mini-map**. Ground trick: the camera never tilts, so each screen row looks at the ground at one fixed distance. Per row it stores the distance D and the step K between pixels (`nav_floor.mem`), so finding the ground spot under each pixel is **one add per pixel**, no division. Far rows are mixed with a haze colour. |
| `hardware_pipeline_nav.v` | copy of `hardware_pipeline.v` with `DISCARD_BEHIND`: walking *inside* the scene puts vertices behind the eye; these triangles are dropped instead of being drawn as huge wrong wedges. |
| `btn_debounce.v`, `buffer_swap.v`, `seg7_driver.v` | shared with the cube game |

**Numbers:** `NUM_VERTICES = 3450` (1150 triangles), `VERTEX_DEPTH = 4096`
(16 RAMB36 of vertex memory). This is the scene that pushed `vertex_memory` and
`transform_engine` past 10 ns and led to the timing fixes in §2.6. Walk speed
3 m/s (6 m/s running), turn speed 84°/s.

---

## 5. Demo 3 — Table tennis (`tt_top`)

**What you see:** a table-tennis table in a room, two rackets and a ball. Two
people play on one board (or against the computer). The ball flies, bounces on
the table, and the score is shown in the corner, with hit / bounce / point sounds
on the audio jack. Three camera views.

### Controls

| Input | Action |
|---|---|
| BTNR / BTNL | Player 1 (near, red): forehand / backhand (also serve) |
| BTNU / BTND | Player 2 (far, black): forehand / backhand |
| BTNC | short press: next camera view (P1 / side / P2) · hold 1 s: new game |
| SW0 / SW1 | computer plays P2 / P1 |
| SW2 | P1 aims by tilting the board |
| SW3 | mute |
| SW4 / SW5 | invert tilt / use the accelerometer Y axis |

**Rules:** a return counts only if you press inside the timing window as the ball
arrives **and** your racket is within reach (0.16 m). First to 11, serve changes
every 2 points. LEDs show buttons, aim or view, server, game over, and **LED15 =
render overrun** (it should never light up).

### How it works

This demo uses **single buffering** but avoids tearing by careful timing instead.
The framebuffer is only read on VGA lines 40–439. Everything is redrawn in the gap.

```
 pixel clock (25.175 MHz)                         render clock (100 MHz)
 ─────────────────────────                        ──────────────────────
 tt_buttons ─► tt_game_core  ── poses + toggle ──► capture poses
 tt_tilt ────►  (one step per frame,               rst_render_n = 0
                 at VGA line 440)                  tt_view_loader: matrix + static scene
 tt_sound ◄──── hit/bounce/point                   tt_obj_animator: 156 moving vertices
                                                   rst_render_n = 1 → clear (sky/floor) + render
 tt_score_overlay ◄──── VGA out ◄───────────────── hardware_pipeline (VTX_WRITE_EN=1)
   (score panel, line 40 / 440 ticks)
```

**Frame timing:** at line 440 (after the last picture line is read) the game takes
one step (~30 clocks, 1.2 µs), publishes the poses and asks for a render. The view
loader and animator rewrite the vertices, then the clear + render take about
**3.1 ms**, well inside the **3.97 ms** before line 40, when the screen starts
reading again. So the picture is never torn. If a render were ever still running at
line 40, LED15 would latch on.

**Modules**

| Module | Job |
|---|---|
| `tt_top.v` | board top: MMCM, open-drain audio pin |
| `tt_game.v` | pipeline instance, render sequencer, all clock-domain crossings |
| `tt_game_core.v` | game logic in the pixel-clock domain: serve, rally, hit window, reach, scoring, ball flight (Q16.16, 1 unit = 10 cm), racket swing. Each frame step is a ~30-clock micro-sequence, so each clock does little work (lots of timing slack at 40 ns). Checked bit-for-bit against a Python model (`tt_game_model.py`). |
| `tt_obj_animator.v` | rewrites the rackets' and ball's vertices: rotate about the vertical axis (sin/cos Q1.14, 64 steps) and translate. 6-stage pipeline, 4 DSP multiplies, **one vertex per clock: 156 + 6 clocks = 1.6 µs**. A hidden ball gets all its vertices on one point → zero-area triangles → dropped by setup. |
| `tt_view_loader.v` | for the selected camera view, writes the 16 matrix words and copies that view's static scene from `tt_views.mem` into vertex memory (each view has its own scene because there is no clipper). One vertex per clock, ~12 µs. |
| `tt_score_overlay.v` | draws the score panel (5 × 7 font, 2× size) over the VGA output, so it costs no render time; also makes the line-40 and line-440 ticks |
| `tt_sound.v` | synthesised sounds (no sample memory): sine table + exponential decay + noise click, 49.2 kHz sample rate, 8-bit PWM at 98 kHz |
| `tt_tilt.v` | accelerometer → P1 aim, with low-pass filter, dead zone (±50 mg) and clamp |
| `tt_buttons.v` | synchroniser, 5.2 ms debounce, press events that wait until the game uses them |
| `adxl362_reader.v` | shared with the cube game |

**Testbenches:** `tb_tt_scene.v`, `tb_tt_game_core.v`, `tb_tt_game.v` (simulation only).

---

## 6. Building a demo in Vivado

1. Create a **new Vivado project for each demo**. `vertex_memory` and
   `matrix_memory` always load files called `vertices.mem` and `matrix.mem`, and
   each demo has its own version of those files.
2. Part: `xc7a100tcsg324-1`.
3. Add the 8 pipeline files from this folder (for navigation, add
   `hardware_pipeline_nav.v` **instead of** `hardware_pipeline.v`), then the demo's
   own `.v` files (each demo top lists them in its header), and the shared helpers
   from `game_files/` where needed.
4. Add that demo's memory files from `Hlab/mem_files/<demo>/`, plus
   `mem_files/recip_lut_q1_17.mem` (and `palette.mem` for the double-buffered
   demos). Mark them as memory-initialisation files so `$readmemh` finds them.
5. Add the demo's constraints file (`game_top.xdc`, `nav_constraints.xdc` or
   `constraints.xdc`) and set the demo top module as top.
6. Run synthesis, implementation and generate the bitstream. Check that
   **WNS ≥ 0** in the timing summary. A ready-made `game_top.bit` is included in
   `game_files/`.

| Demo | Top | Constraints | Pipeline mode |
|---|---|---|---|
| Cube game | `game_top` | `game_files/game_top.xdc` | `DOUBLE_BUF=1` |
| Navigation | `nav_top` | `navigation_top_files/nav_constraints.xdc` | `DOUBLE_BUF=1`, `DISCARD_BEHIND=1` |
| Table tennis | `tt_top` | `tt_game_top_files/constraints.xdc` | `VTX_WRITE_EN=1`, sky/floor clear |

---

## 7. Glossary

| Term | Meaning |
|---|---|
| **BRAM** | Block RAM: memory blocks inside the FPGA (135 × 36 Kbit on this chip) |
| **DSP / DSP48E1** | hard multiplier blocks inside the FPGA (240 on this chip); a 25 × 18 multiply fits in one |
| **LUT / FF** | the FPGA's basic logic cells (look-up tables) and flip-flops (1-bit registers) |
| **MMCM** | clock generator inside the FPGA that makes new clock frequencies |
| **Latency** | how many clocks one item takes to get through a stage |
| **Throughput** | how many items a stage can accept per clock |
| **Critical path / WNS** | slowest register-to-register path; WNS (worst negative slack) < 0 means it does not fit in the clock period |
| **Pipelining** | splitting work into stages with registers in between, so a new item can start every clock |
| **Saturation** | clamping an overflowing result to the largest / smallest value instead of letting it wrap |
| **Fixed point (Qa.b)** | an integer with an implied binary point, *a* integer bits and *b* fraction bits |
| **NDC** | normalised device coordinates: −1…+1 on each axis after dividing by W |
| **Bounding box** | the smallest pixel rectangle that contains the triangle |
| **Edge function** | `A·x + B·y + C`; its sign tells which side of a triangle edge a pixel is on |
| **Z-buffer** | per-pixel memory of the nearest depth so far; a new pixel is drawn only if it is nearer |
| **Back-face culling** | throwing away triangles that face away from the camera |
| **Double buffering / tearing** | drawing into a hidden buffer and swapping, so the screen never shows a half-drawn frame (tearing) |
| **Vertical blanking / vsync** | the gap between two VGA frames, when no picture is being sent |
| **CDC / 2-FF synchroniser** | clock domain crossing: passing a signal safely between two unrelated clocks, using two flip-flops in a row |
| **Read-after-write hazard / forwarding** | a value is read before an earlier write to it has finished; forwarding passes the new value directly |
