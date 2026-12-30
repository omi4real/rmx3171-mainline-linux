# Milestone 5C Phase 2: Post-`HS2` SIM-Less AT Channel Blueprint (RMX3171 / MT6769Z)

> **Scope & Safety Guardrails:**
> - **SIM-less, zero-eMMC-write bring-up only.** All `CCCI_FS` (`ch 14/15`) operations remain backed exclusively by the existing ephemeral in-RAM `shadow_fs_state` in `drivers/soc/mediatek/rmx3171_md1_probe.c` — zero reads/writes to eMMC `nvram`/`nvdata`/`protect1`/`protect2` partitions.
> - **Zero CLDMA required for Phase 2.** On MediaTek Gen93 (`MD_GENERATION == 6293`, MT6768/MT6769Z), `MD1_NORMAL_HIF` is `CCIF_HIF_ID` (`AP_CCIF0` shared-memory ringbuffers in `md-smem-ncache@72000000 + 0x28000`). Only `ccmni*` IP data uses CLDMA (`MD1_NET_HIF`).
> - **No undocumented BL31 SMCs** (`0x505` / `0x206`) and **no RF transmission** (`AT+CFUN=1` is out of scope until Phase 3 with verified read-only NVRAM calibration).

---

## 1. Verified Gen93 CCIF0 Ringbuffer & CCCI Channel Map (Post-`HS2`)

Every queue below is already initialized by `md1_init_ccif_ringbufs()` in `drivers/soc/mediatek/rmx3171_md1_probe.c` (`MD_SMEM_CCISM_MCU_OFF = 0x28000`, `span = 0xb0140`).

### 1.1 Exact Channel-to-Queue Mapping (`MD_GENERATION == 6293`)

| Function | CCCI RX Ch (MD→AP) | CCCI TX Ch (AP→MD) | CCIF0 RingQ | Ring Size (RX / TX) | Post-`HS2` Requirement |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Control (`ccci_ctrl`)** | `0` (`CCCI_CONTROL_RX`) | `1` (`CCCI_CONTROL_TX`) | **Q0** (+ SRAM bit 15) | `80 KiB / 128 KiB` | HS1/HS2 complete; monitor `MD_EX` (`0x4`), `MD_EX_REC_OK` (`0x6`), `MD_EX_PASS` (`0x8`). |
| **System Msg (`ccci_sys`)** | `2` (`CCCI_SYSTEM_RX`) | `3` (`CCCI_SYSTEM_TX`) | **Q0** | `80 KiB / 128 KiB` | **Required:** Answer `MD_GET_BATTERY_INFO` (`0x105`) with current VBAT (mV); log & drain `MD_SIM_TYPE` (`0x107`), `MD_TX_POWER` (`0x102`), `MD_RF_TEMPERATURE` (`0x103`), `TEST_MSG_ID_MD2AP` (`0x114`). |
| **Status Poller (`ccci_poll`)** | `67` (`CCCI_STATUS_RX`) | `68` (`CCCI_STATUS_TX`) | **Q0** | `80 KiB / 128 KiB` | **Recommended keepalive:** AP-initiated ping every 15 s (`data[0]=0xffffffff`, `data[1]=0`); MD1 echoes back on `ch 67`. |
| **RPC (`ccci_rpc_k`)** | `32` (`CCCI_RPC_RX`) | `33` (`CCCI_RPC_TX`) | **Q1** | `80 KiB / 40 KiB` | **Critical (must keep alive post-`HS2`):** Existing `md1_handle_rpc_pkt()` must continue servicing Q1 after `HS2` so MD1 tasks never block waiting for RPC replies. |
| **IPC (`ccci_ipc_*`)** | `34` (`CCCI_IPC_RX`) | `36` (`CCCI_IPC_TX`) | **Q1** | `80 KiB / 40 KiB` | Drain & log (discard unsolicited indications cleanly so Q1 RX never stalls). Note `35`/`37` are `_ACK` slots. |
| **META / Log Ctrl (`UART1`)** | `6` (`CCCI_UART1_RX`) | `8` (`CCCI_UART1_TX`) | **Q1** | `80 KiB / 40 KiB` | Drain & discard. **Do NOT send AT commands on `ch 6/8`** — `UART1` is META/log control, not AT. |
| **MD Log (`ttyC1`)** | `42` (`CCCI_MD_LOG_RX`) | `43` (`CCCI_MD_LOG_TX`) | **Q2** | `40 KiB / 8 KiB` | Drain & discard (optional ring-log capture) so MD1 logger never back-pressures Q2. |
| **Shadow FS (`ccci_fs`)** | `14` (`CCCI_FS_RX`) | `15` (`CCCI_FS_TX`) | **Q4** (`DATA_FSD_Q`) | `20 KiB / 20 KiB` | **Critical (must keep alive post-`HS2`):** Existing in-RAM `md1_handle_fs_chunk()` / `shadow_fs_dispatch()` must continue servicing post-`HS2` NVRAM/FS calls with **zero eMMC I/O**. |
| **AT / MUX (`ttyC0` / `UART2`)** | **`10` (`CCCI_UART2_RX`)** | **`12` (`CCCI_UART2_TX`)** | **Q5** (`DATA_AT_CMD_Q`) | `20 KiB / 20 KiB` | **Primary SIM-less AT channel.** Note: TX is **`12`** (not `11` — `11` is `CCCI_UART2_RX_ACK` and `13` is `CCCI_UART2_TX_ACK`). |
| **IMS (`imsv/c/a/dc/em`)** | `53, 55, 57, 59, ...` | `52, 54, 56, 58, ...` | **Q6** | `64 KiB / 64 KiB` | Drain & discard if any unsolicited packets appear. |

> **Important Gen93 Channel Number Traps Avoided:**
> 1. `CCCI_UART2_RX / TX` is **`10 / 12`** on **CCIF0 Q5** (NOT `6/7`, which are `CCCI_UART1_RX` and `CCCI_UART1_RX_ACK`).
> 2. `CCCI_STATUS_RX / TX` is **`67 / 68`** on **CCIF0 Q0** (NOT `66`, which is `CCCI_CCMNI3_DL_ACK`).
> 3. Every TX packet across all channels MUST maintain a monotonic per-channel 15-bit sequence number with `assert_bit = BIT(31)` via the existing `md1_encode_tx_ch_seq(s, ch)` (`ch | (seq << 16) | BIT(31)`), because AP advertised `MISC_INFO_CCCI = 0x3` (`SEQ_CHECK | POLL_MD_EN`) in Feature 10 during `HS1`→`HS2`.

---

## 2. Wire Formats & Post-`HS2` Keepalive / Anti-WDT Behavior

### 2.1 Why MD1 Can Hang or WDT After `HS2` (and How to Prevent It)

In `rmx3171_md1_probe.c`:
- `WDT_MD_MODE_KEY` (`0x55000030`) currently disables MD1's hardware RGU watchdog during bring-up, **but** MD1's internal RTOS (`md1rom`) still enters fatal exception (`CCIF_D2H_EX_INIT_BIT` / `MD_EX`) or deadlocks if:
  1. **Q1 (`CCCI_RPC`) or Q4 (`CCCI_FS`) stops being drained/replied after `HS2`.** Right now `run_stage6_p1b_s3()` breaks out of its event loop and tears down MD1 immediately upon receiving `HS2`. In Phase 2, the event loop MUST transition into a persistent background kthread/workqueue that keeps servicing Q0–Q6 continuously until explicit teardown/rmmod.
  2. **Q0 (`CCCI_SYSTEM_RX = 2`) requests go unanswered.** Specifically, `MD_GET_BATTERY_INFO` (`0x105`) expects a reply on `CCCI_SYSTEM_TX` (`ch 3`, Q0) carrying VBAT in millivolts (e.g., read from `power_supply` or safe nominal `4000` mV fallback).
  3. **Q2 (`CCCI_MD_LOG_RX = 42`) or Q5 (`CCCI_UART2_RX = 10`) fills up** because nobody advances `rx_control.read`. All active queues Q0–Q6 must be drained on every CCIF0 IRQ.

### 2.2 Exact 16-Byte `ccci_header` Wire Formats

#### A. Control / System / Status Messages (CCIF0 Q0 — `ch 3` / `ch 68`)
```c
struct ccci_header hdr = {
    .data[0]  = cpu_to_le32(CCCI_MAGIC_NUM),              /* 0xffffffff */
    .data[1]  = cpu_to_le32(msg_id),                      /* e.g. 0x105 or 0x0 for STATUS_TX */
    .channel  = cpu_to_le32(md1_encode_tx_ch_seq(s, ch)), /* 3 (SYS_TX) or 68 (STATUS_TX) */
    .reserved = cpu_to_le32(param),                       /* e.g. vbat_mv for 0x105, 0 for poll */
};
/* Transmit via ccif_rb_write_pkt(s, 0, &hdr, sizeof(hdr)); */
```

- **Status Keepalive Poll (`CCCI_STATUS_TX = 68` → `CCCI_STATUS_RX = 67`):**
  - Every `15 s` after `HS2`, send 16-byte header on Q0 (`ch = 68`, `data[0] = 0xffffffff`, `data[1] = 0`, `reserved = 0`).
  - Expect 16-byte echo on Q0 with `ch == 67` within `15 s`; log round-trip latency and treat timeout as MD1 hang (never force-assert automatically during early Phase 2 testing).

#### B. AT Command Packets (CCIF0 Q5 — `ch 12` TX / `ch 10` RX)
In Gen93 `port_char.c`, `ttyC0` has `PORT_F_ADJUST_HEADER` (NO `PORT_F_USER_HEADER`), so the kernel wraps raw ASCII AT payloads in a 16-byte `ccci_header` on TX and strips the 16-byte header on RX:

```c
/* TX (AP -> MD1, CCIF0 Q5, ch = 12): */
struct ccci_header hdr = {
    .data[0]  = cpu_to_le32(0),
    .data[1]  = cpu_to_le32(sizeof(hdr) + payload_len),
    .channel  = cpu_to_le32(md1_encode_tx_ch_seq(s, CCCI_CH_AT_TX)), /* 12 */
    .reserved = cpu_to_le32(0),
};
/* Buffer = [16B hdr][ASCII payload e.g. "ATI\r"], total <= 3584 B (well inside 20 KiB Q5 TX) */
/* Transmit via ccif_rb_write_pkt(s, 5, pkt, sizeof(hdr) + payload_len); */
```

- **RX (MD1 → AP, CCIF0 Q5, `ch == 10`):**
  - Verify `pkt_len > sizeof(struct ccci_header)`.
  - Compute payload length as `min(le32_to_cpu(hdr.data[1]), pkt_len) - sizeof(struct ccci_header)` (guarding against `data[1] < 16`).
  - Payload bytes at `pkt + 16` are raw ASCII AT response / URC lines (`\r\nOK\r\n`, `+EIND: 128`, etc.).
- **Raw AT vs GSM 07.10 MUX (`AT+CMUX`):**
  - Immediately after `HS2`, MD1's `ATCI`/`L4C` listens on `CCCI_UART2` (`ch 10/12`) in **plain raw ASCII AT mode**. It only switches into GSM 07.10 multiplexed DLC framing if userspace sends `AT+CMUX=...` (which Android's `gsm0710muxd` does).
  - By **not** sending `AT+CMUX`, Phase 2 can probe AT commands directly over `CCCI_UART2` with zero mux daemon!
  - **Early URC Buffering:** Just like Gen93 `port_char.c` (which explicitly buffers `CCCI_UART2_RX` even when `usage_cnt == 0`), enqueue early post-`HS2` `ch 10` packets (e.g., `+EIND: 128` modem-ready URC) into a bounded RX queue (e.g., 64 packets) until userspace opens the port.

---

## 3. SIM-Less AT Probe Verification Sequence

Once `HS2` (`MD_INIT_BOOT_READY`) is received and `+EIND` / Q5 is active (wait ~1–2 s or until first URC), send only read-only / non-RF-transmitting AT commands:

1. `AT\r` → Expect `OK` (proves end-to-end Q5 TX/RX + `tx_seq[12]` framing).
2. `ATE0\r` → Disable command echo for clean parsing (`OK`).
3. `ATI\r` → Modem manufacturer / model / revision string.
4. `AT+CGMR\r` → Baseband firmware version (should match `md1rom` build string).
5. `AT+GSN\r` → IMEI / serial check *(Note: with ephemeral blank RAM shadow FS, MD1 may report default/zeroed IMEI — **expected** and proves zero eMMC NVRAM touched! Redact real IMEI if ever present in logs).*
6. `AT+CPIN?\r` → Expect `+CME ERROR: 10` (SIM not inserted) — confirms SIM-less path without crash.
7. `AT+CFUN?\r` → Confirm radio functionality state (do **not** issue `AT+CFUN=1`).

---

## 4. Cleanest Mainline Architecture to Expose the AT Port

### 4.1 Recommended Primary Path: Upstream Linux `WWAN` Subsystem (`WWAN_PORT_AT` → `/dev/wwan0at0`)

Linux 7.4 already ships the mainline `drivers/net/wwan/wwan_core.c` subsystem (used upstream by MediaTek's own `drivers/net/wwan/t7xx/t7xx_port_wwan.c` for `PORT_CH_UART2_RX/TX`). Using `WWAN_PORT_AT` is **dramatically cleaner, smaller (~80 LoC), and more upstream-aligned** than writing a custom `tty_driver` (`/dev/ttyC0`):

- **Device node:** Automatically creates `/dev/wwan0at0` (standard `wwan` char port; works directly with `socat`, `minicom`, `picocom`, `atinout`, `mmcli`/ModemManager).
- **Zero TTY line-discipline boilerplate:** `wwan_core` handles open/close, `poll()`, blocking/non-blocking `read()`/`write()`, `sk_buff` RX queueing, and TX fragment sizing (`caps.frag_len = 3568`, `caps.headroom_len = sizeof(struct ccci_header)`).
- **Kconfig:** Add `CONFIG_WWAN=y` (or `m`, ~15 KiB) in `arch/arm64/configs/rmx3171.config`; zero new external dependencies.

#### Minimal Wiring Over Existing `rmx3171_md1_probe.c` CCIF0 Engine

```
  Userspace (atinout / picocom / python)
              │  open / read / write / poll
              ▼
        /dev/wwan0at0  (drivers/net/wwan/wwan_core.c, WWAN_PORT_AT)
              │  wwan_port_ops { .start, .stop, .tx }
              │  wwan_port_rx(port, skb)
              ▼
   rmx3171_md1_probe.c  (opt-in param: test_p2_at=1, or dedicated mtk_ccci_at.ko)
     ├── Persistent kthread ("md1-ccif0-loop") spawned after HS2:
     │     ├── Q0: ch 0 (ctrl/EX), ch 2->3 (sysmsg: 0x105 VBAT), ch 68->67 (15s status poll)
     │     ├── Q1: ch 32->33 (existing RPC stub), drain ch 6 (UART1) & ch 34 (IPC)
     │     ├── Q2: drain ch 42 (MD_LOG)
     │     ├── Q4: ch 14->15 (existing in-RAM shadow FS — ZERO eMMC writes!)
     │     ├── Q5: ch 10 -> strip 16B hdr -> alloc skb -> wwan_port_rx(s->at_port, skb)
     │     └── Q6: drain unsolicited IMS
     └── TX path (wwan_port_ops.tx, serialized by s->tx_lock mutex):
           └── prepend 16B ccci_header (ch=12, tx_seq[12], BIT(31)) -> ccif_rb_write_pkt(s, 5, ...)
```

### 4.2 Two-Step Incremental Implementation Plan (Zero Risk to `feat/modem-ccci`)

1. **Step 2A — In-Kernel Post-`HS2` Loopback Smoke Test (No `CONFIG_WWAN` needed yet):**
   - Add an opt-in module param `test_p2_at_smoke=1` (keeps default idle load 100% unchanged).
   - After `HS2`, keep the Q0–Q6 event loop running for 5–10 s, answer `CCCI_SYSTEM_RX` (`0x105`), send one `CCCI_STATUS_TX` (`ch 68`) ping, then inject `ATI\r` and `AT+CGMR\r` directly onto Q5 (`ch 12`) and log the raw ASCII response arriving on Q5 (`ch 10`), then execute clean `md1_session_teardown()`.
   - **Proves:** Q5 `ch 10/12` AT channel works live on RMX3171 hardware before adding any userspace chardev lifecycle.
2. **Step 2B — Expose `/dev/wwan0at0` (`WWAN_PORT_AT`) with Safe Lifecycle:**
   - Enable `CONFIG_WWAN=y` in `rmx3171.config`.
   - Convert the post-`HS2` loop into a persistent kthread started in `.probe()` (gated by opt-in `enable_at_port=1` until fully hardened) and stopped cleanly via `kthread_stop()` in `.remove()`.
   - Serialize all `ccif_rb_write_pkt()` calls to Q5 (or per-queue `mutex tx_lock[CCIF_RINGQ_COUNT]`) so `wwan_port_ops.tx` (userspace process context) and the RX/keepalive kthread never race on ringbuffer pointers or `APCCIF_BUSY`/`APCCIF_TCHNUM`.
   - On `.remove()` (`rmmod`):
     1. Call `wwan_remove_port(s->at_port)` first (blocks until open fds detach from ops).
     2. Optionally send `AT+EPOF\r` on Q5 (graceful modem power-off, bounded 1 s wait) while Q1/Q4 shadow FS still runs.
     3. Stop the `md1-ccif0-loop` kthread.
     4. Run existing `md1_session_teardown()` (frees IRQs, powers off MD1 PD, restores `SPM`/`TOPCKGEN`/`vmodem`, frees RAM shadow FS).

### 4.3 Hard eMMC NVRAM Safety Checklist

- **Compile-time / structural invariant:** The module imports **no** block-layer, VFS file-open (`filp_open`/`kernel_write`), or MMC APIs; `shadow_fs_state` lives strictly in `kvzalloc()` RAM and is wiped by `shadow_fs_free()` on teardown.
- **AT command hygiene during Phase 2:** Do not run `AT+CFUN=1`, `AT+EGMR=1,...` (IMEI write), or `AT+EPIN` SIM-write commands; restrict testing to read-only identification (`AT`, `ATI`, `AT+CGMR`, `AT+GSN`, `AT+CPIN?`, `AT+CFUN?`).
- **Exception safety:** If `CCIF_D2H_EX_INIT_BIT` or `md_wdt` fires while `/dev/wwan0at0` is open, immediately reject new TX with `-ENODEV`, dump `MDSS_DBG` + `EX_LOG` via existing `md1_dump_smem_diag_summary()`, and do not retry blindly.
