# ESP32 Hardware PWM Component for Sming

A comprehensive C++ wrapper for the ESP32 LEDC PWM functionality, designed for the Sming framework.

## Experimental shared fade worker

This branch uses **one FreeRTOS worker**, unpinned by default (priority idle + 2,
4096-byte stack), for all instances. It runs on single-core and multi-core
FreeRTOS configurations.

Set the Sming build variable `HWPWM_SERVICE_CORE=0` or `HWPWM_SERVICE_CORE=1`
to pin the worker to an enabled CPU. Leave it empty for the default unpinned
behavior. Changing the setting triggers a component rebuild; selecting a CPU
outside `portNUM_PROCESSORS` fails compilation (for example, core 1 on a
single-core build).

Affinity only controls worker placement, not Sming callback delivery.
Completion notifications still use `System.queueCallback()`, so concurrent
posting requires a correctly synchronized Sming dispatcher even when this
worker is unpinned. Affinity does not fix dispatcher races or guarantee
recovery after a tcpip mailbox rejection.

The LEDC ISR publishes completion signals in internal RAM under a short
FreeRTOS ISR critical section and wakes the worker. The worker consumes
intermediate split segments and reloads hardware without entering the Sming
dispatcher. Zero-range fades use absolute
microsecond deadlines and one shared `esp_timer` wakeup, not `SimpleTimer`.
Spread-spectrum updates share this worker as well.

**Logical boundaries deliberately still wait for Sming.** The worker publishes
one ordered completion per logical fade and pauses that channel. On the Sming
task, `onFadeDone` runs **before** the next logical fade starts. Clearing,
replacing or enqueueing inside the callback changes the continuation; no old
continuation is applied after a reset/replacement. A blocked Sming loop therefore
still adds gaps between logical fades, but not between their split segments.
Wrap/error notifications also run deferred on Sming; API return values remain
synchronous. Wrap is reported when the final cyclic entry is selected, as
before, but its delegate is no longer called synchronously from `startQueue`.

All queue/hardware mutations and callback registration serialize with the worker
using a recursive task mutex. No application delegate runs under that mutex;
the ISR never takes it. Failed `System.queueCallback` posts retry at least once
per FreeRTOS tick until accepted. Notifications carry instance IDs and queue
generations, not object addresses; both late ISRs and already-posted global
trampolines remain safe after destruction. `hasPendingCallbacks()` includes
pending ISR results and pending/executing notifications, but not an unfinished
hardware fade/hold. Destruction cancels pending notifications. As with other
C++ objects, callers must not race destruction with their own method calls or
an application callback executing on another task. Self-deletion from a Sming
callback is supported.

Instances must own distinct hardware channels; overlapping allocations are
rejected. The LEDC fade service remains globally installed. The classic ESP32's
lack of `SOC_LEDC_SUPPORT_FADE_STOP` still limits cancellation: clearing queues
and notifications is supported, but stopping the physical ramp is not. IDF
hardware operations may synchronously wait for a ramp on these targets.
Global PWM objects may precede IDF timer-service initialization; the worker
retries creation of its shared deadline timer after startup rather than failing
the PWM constructor. Successful LEDC timer configuration is tracked immediately
so teardown also releases channels/timers when `setFrequency()` was never called.

### Controller-owned banks and channel views

An application can own one instance per populated LEDC speed-mode/timer bank
and give lights non-owning channel assignments. Configure frequency, spread
spectrum and phase placement on the bank owner. Channel indices are positions
in the bank's complete GPIO vector, not positions within an individual light.

Use `updateChan(channel)` to flush only an assigned channel's staged write,
without latching another client's writes or replaying completed fades.
`hasPendingCallbacks(channel)` includes that channel's ISR, queued and executing
notifications, including callbacks which reset their queue. The original
whole-instance `update()` and `hasPendingCallbacks()` remain available.
Callback delegates are still instance-wide; polling light views must not
overwrite them with per-light delegates. The owner must outlive all views.

This arrangement provides one modulation schedule per centrally owned bank;
legacy constructors do not enforce unique timer ownership.

### Timing and calibration

The previous **1500 µs Sming-dispatch estimate is not a worker measurement**.
The uncalibrated default is now **zero compensation**, for all segments.
`setReloadOverheadUs`, explicit calibration tables, carry reset rules and
frequency-change recalculation retain their units and behavior.
Automatic calibration headers must contain `#define HWPWM_CALIB_WORKER 1`;
legacy headers remain present but are not automatically installed.
Regenerate them rather than relabeling old measurements.

`TimingTest_HwPWM` emits the new marker, starting with correction disabled.
Its microfade channel measures **logical** transitions, including Sming load;
that value is not necessarily suitable for intermediate worker reloads.
Use `FadeTiming_HwPWM` traces and a logic analyser to distinguish ISR-to-worker
reload gaps from logical callback gaps before choosing a common channel
override. ESP32-C3 release hardware validation at 8 kHz/12-bit now covers the
timing and callback samples, including split continuation through a two-second
Sming-task stall, zero-range holds, reentrant FIFO/CYCLIC/streaming callbacks and
two independent instances. See their READMEs for serial timing results.
Physical edge timing, deadline-jitter distributions, CPU affinity benefits and
other targets remain unmeasured; the default compensation remains zero.

### Native regression tests

Run `make -C tests/native test`. The production `.cpp` is compiled against
small host SDK mocks, both with and without fade-stop capability. Tests cover
split chaining without Sming, logical barriers, failed-post retries, timed/zero
holds, reentrant clear/replace/enqueue, FIFO/CYCLIC, capacity errors,
calibration, shared instances, concurrent public/worker serialization and
teardown (including late ISR, queued trampoline and self-deletion).
Deferred timer initialization and hardware release without frequency setters
have dedicated regressions.
The suite also checks unpinned creation and explicit core 0 (single-core) and
core 1 (dual-core) placement.
The existing production cycle-selection tests are included.
These mocks do not reproduce the IDF ISR/driver timing or FreeRTOS scheduler.
The **Native Tests** GitHub Actions workflow runs this suite on every push and
pull request, and can also be started manually. It needs no Sming SDK or hardware.

`update()` latches only staged duty/phase writes. It does not re-trigger idle
channels after a fade: LEDC retains the ramp configuration after completion,
so an unconditional duty update can replay that ramp even when the cached
target is zero. Native regressions cover this sequence and staged-write latching.

## Features

- **Multiple PWM Instances**: Create multiple independent PWM instances with different configurations
- **Flexible Configuration**: Support for different frequencies, duty resolutions (1-20 bits), and speed modes
- **Phase Shifting**: Built-in support for phase shifting to reduce EMI
- **Spread Spectrum**: Optional spread-spectrum modulation to further reduce EMI: the base frequency is swept through `base ± WidthPercent%` as a jittered triangular ramp with a small bounded step per update (one update every `Subsampling` PWM cycles, at least two cycles apart). Updates are deferred while a hardware fade is active, a staged duty write awaits `update()`, or — on the classic ESP32 — a previous duty latch is still pending in hardware. Sweeping a running timer is not artefact-free at low duty on **any** bank: on low-speed timers a divider re-latch can make a channel miss its equality-matched turn-off point and emit a full-brightness PWM cycle, and on every timer — including classic-ESP32 high-speed timers with their TRM-documented glitch-free changeover — the sweep itself amplitude-modulates the light when pulses are only microseconds wide, because a frequency-dependent fraction of each pulse is lost to switching edges (hardware-verified as visible ripple at the triangle traversal period, e.g. 10–20 ms at 8 kHz with `Subsampling = 4`). Both artefacts are only *visible* at low brightness — where the LED current, and with it the EMI energy worth spreading, is low as well (both scale with duty). The sweep is therefore gated on brightness on **all banks**: it only steps while every lit channel's duty is at or above `GateDutyPercent` of full scale (default 30 %, `0` = ungated, ±2 points hysteresis so a hovering duty doesn't toggle the sweep); below the gate it freezes **in place** — no step and no return-to-base, which would itself be an artefact-prone divider write — and resumes from the frozen offset when brightness recovers. Fully-off channels don't hold the gate closed. Note that the default of 30 % assumes roughly 1 kHz PWM: at higher base frequencies the pulses are proportionally shorter, edge losses make the frequency-dependent brightness modulation proportionally larger, and a higher gate value may be needed (the gate is deliberately not auto-scaled with frequency).
- **Hardware Fade**: Hardware-accelerated linear fade transitions via the ESP32 LEDC fade engine
- **Hardware Duty Dithering**: The LEDC duty register carries 4 fractional bits on every ESP32 variant — the hardware raises the integer duty by one in `frac` out of every 16 PWM cycles, with zero CPU cost. The extended (Q4 fixed-point) duty API (`setDutyChanExt`, `fadeChanExt`, …) exposes these bits, giving 16× finer effective brightness steps. This smooths the clearly visible first few duty steps at the bottom of the brightness range. Enabled by default; `setDitherEnabled(false)` reverts to nearest-integer rounding.
- **Robust register sequencing** (techniques shared with ESPHome's LEDC output): the LEDC peripheral is reset once at boot before the first instance configures anything, clearing stale timers and armed duty latches left behind by a soft reboot (this assumes all LEDC users in the application go through this library); after any timer frequency change (`setFrequency()` or a spread-spectrum sweep step) duty + hpoint + dither fraction are unconditionally re-staged and re-latched on all idle channels; and on the classic ESP32 (no `SOC_LEDC_SUPPORT_FADE_STOP`) optional register writes — spread-spectrum steps and post-fade dither-fraction restores — are deferred while a channel's previous duty latch (`conf1.duty_start`) is still pending, instead of arming a second update on top of it.
- **Fade Queue**: Per-channel FIFO and CYCLIC fade queues with completion callbacks

## ESP32 LEDC Hardware Overview
```
 * the ESP32 PWM Hardware is much more powerful than the ESP8266, allowing wider PWM timers (up to 20 bit)
 * as well as much higher PWM frequencies (up to 40MHz for a 1 Bit wide PWM)
 * 
 * Overview:
 * +------------------------------------------------------------------------------------------------+
 * | LED_PWM                                                                                        |
 * |  +-------------------------------------------+   +-------------------------------------------+ |
 * |  | High_Speed_Channels¹                      |   | Low_Speed_Channels                        | |
 * |  |                   +-----+     +--------+  |   |                   +-----+     +--------+  | |
 * |  |                   |     | --> | h_ch 0 |  |   |                   |     | --> | l_ch 0 |  | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  | | h_timer 0 | --> |     |                 |   | | l_timer 0 | --> |     |                 | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  |                   |     | --> | h_ch 1 |  |   |                   |     | --> | l_ch 1 |  | |
 * |  |                   |     |     +--------+  |   |                   |     |     +--------+  | |
 * |  |                   |     |                 |   |                   |     |                 | |
 * |  |                   |     |     +--------+  |   |                   |     |     +--------+  | |
 * |  |                   |     | --> | h_ch 2 |  |   |                   |     | --> | l_ch 2 |  | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  | | h_timer 1 | --> |     |                 |   | | l_timer 1 | --> |     |                 | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  |                   |     | --> | h_ch 3 |  |   |                   |     | --> | l_ch 3 |  | |
 * |  |                   |     |     +--------+  |   |                   |     |     +--------+  | |
 * |  |                   | MUX |                 |   |                   | MUX |                 | |
 * |  |                   |     |     +--------+  |   |                   |     |     +--------+  | |
 * |  |                   |     | --> | h_ch 4 |  |   |                   |     | --> | l_ch 4 |  | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  | | h_timer 2 | --> |     |                 |   | | l_timer 2 | --> |     |                 | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  |                   |     | --> | h_ch 5 |  |   |                   |     | --> | l_ch 5 |  | |
 * |  |                   |     |     +--------+  |   |                   |     |     +--------+  | |
 * |  |                   |     |                 |   |                   |     |                 | |
 * |  |                   |     |     +--------+  |   |                   |     |     +--------+  | |
 * |  |                   |     | --> | h_ch 6 |  |   |                   |     | --> | l_ch 6²|  | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  | | h_timer 3 | --> |     |                 |   | | l_timer 3 | --> |     |                 | |
 * |  | +-----------+     |     |     +--------+  |   | +-----------+     |     |     +--------+  | |
 * |  |                   |     | --> | h_ch 7 |  |   |                   |     | --> | l_ch 7²|  | |
 * |  |                   |     |     +--------+  |   |                   |     |     +--------+  | |
 * |  |                   +-----+                 |   |                   +-----+                 | |
 * |  +-------------------------------------------+   +-------------------------------------------+ |
 * +------------------------------------------------------------------------------------------------+
 * ¹ High speed channels are only available when SOC_LEDC_SUPPORT_HS_MODE is defined as 1
 * ² The ESP32C3 does only support six channels, so 6 and 7 are not available on that SoC
 * 
 * The nomenclature of timers in the high speed / low speed blocks is a bit misleading as the idf api 
 * speaks of "speed mode", which, to me, implies that this would be a mode configurable in a specific timer
 * while in reality, it does select a block of timers.
 * 
 * Maximum Timer width for PWM:
 * ============================
 * esp32   SOC_LEDC_TIMER_BIT_WIDE_NUM  (20)
 * esp32c3 SOC_LEDC_TIMER_BIT_WIDE_NUM  (14)
 * esp32s2 SOC_LEDC_TIMER_BIT_WIDE_NUM  (14)
 * esp32s3 SOC_LEDC_TIMER_BIT_WIDE_NUM  (14)
 * 
 * Number of Channels:
 * ===================
 * esp32   SOC_LEDC_CHANNEL_NUM         (8)
 * esp32c3 SOC_LEDC_CHANNEL_NUM         (6)
 * esp32s2 SOC_LEDC_CHANNEL_NUM         (8)
 * esp32s3 SOC_LEDC_CHANNEL_NUM 		(8)
 *
 * Some SoSs support a mode called HIGHSPEED_MODE which is essentially another full block of PWM hardware 
 * that adds SOC_LEDC_CHANNEL_NUM channels. 
 * Those Architectures have SOC_LEDC_SUPPORT_HS_MODE defined as 1.
 * In esp-idf-4.3 that's currently only the esp32 SOC 
 * 
 * Supports highspeed mode:
 * ========================
 * esp32 SOC_LEDC_SUPPORT_HS_MODE	(1)
 * 
 * hardware technical reference: 
 * =============================
 * https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf#ledpwm
 * 
 * Overview of the whole ledc-system here: 
 * https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/ledc.html
 * 
```
## Quick Start

### Basic Usage

```cpp
#include <SmingCore.h>
#include <Esp32HardwarePwm.h>

// Define pins for PWM output
std::vector<uint8_t> pwm_pins = {2, 4, 5, 18};

void init() {
    Serial.begin(SERIAL_BAUD_RATE);

    // Create PWM instance with default settings (10-bit, 1 kHz)
    Esp32HardwarePwm pwm(pwm_pins);

    if (pwm.isInitialized()) {
        pwm.setDutyChan(0, 256);              // raw duty on channel 0 (25 % of 1023)
        pwm.setDutyChan(1, 512);              // 50 % on channel 1
        pwm.analogWrite(pwm_pins[2], 768);    // legacy pin-indexed write

        Serial.println("PWM initialized successfully");
    } else {
        Serial.println("PWM initialization failed");
    }
}
```

### Advanced Configuration

```cpp
#include <SmingCore.h>
#include <Esp32HardwarePwm.h>

std::vector<uint8_t> led_pins = {12, 13, 14};

Esp32HardwarePwm pwm(led_pins, Esp32HardwarePwm::Config{
    .timer = {
        .resolution = LEDC_TIMER_12_BIT,  // 12-bit (0-4095)
        .frequency  = 20000,              // 20 kHz
    },
    .phaseShift = {
        .mode = Esp32HardwarePwm::PhaseShiftMode::AUTO,
    },
});

void init() {
    if (pwm.isInitialized()) {
        pwm.fadeChan(0, pwm.getMaxDuty(), 2000);         // fade to 100% over 2 s
        pwm.fadePercentChan(1, 50.0f, 1500);               // fade to 50% over 1.5 s
    }
}
```

## API Reference

### Configuration

All configuration is passed through the nested `Esp32HardwarePwm::Config` aggregate:

```cpp
struct Esp32HardwarePwm::Config {
    ledc_channel_t channelStart = LEDC_CHANNEL_0;  // first LEDC channel to allocate
    TimerConfig        timer          = {};         // frequency, resolution, timer index
    PhaseShiftConfig   phaseShift     = {};         // OFF / AUTO / MANUAL
    SpreadSpectrumConfig spreadSpectrum = {};       // OFF / ON
};

struct TimerConfig {
    ledc_mode_t      speed_mode  = LEDC_LOW_SPEED_MODE;
    ledc_timer_bit_t resolution  = LEDC_TIMER_10_BIT;  // 1-20 bits
    ledc_timer_t     timer_num   = LEDC_TIMER_0;
    uint32_t         frequency   = 1000;               // Hz
    ledc_clk_cfg_t   clk_cfg     = LEDC_AUTO_CLK;
};

struct PhaseShiftConfig {
    PhaseShiftMode      mode            = PhaseShiftMode::OFF;
    std::vector<int>    manual_hpoints  = {};  // one per pin, MANUAL mode only
};

struct SpreadSpectrumConfig {
    SpreadSpectrumMode mode            = SpreadSpectrumMode::OFF;
    uint8_t            WidthPercent    = 0;   // deviation as % of base frequency
    uint16_t           Subsampling     = 0;   // PWM cycles between updates
    uint8_t            GateDutyPercent = 30;  // brightness gate (all banks), % of full scale (0 = ungated)
};
```

### Main Class: Esp32HardwarePwm

#### Constructors

At its most basic the constructor only needs a pin list; all other settings default to 10-bit / 1 kHz / `LEDC_TIMER_0` / low-speed mode.

```cpp
Esp32HardwarePwm(std::vector<uint8_t>& pins);
Esp32HardwarePwm(std::vector<uint8_t>& pins, const Config& config);
```

> **Multiple instances**: each instance must use a distinct set of LEDC channels.  Set `config.channelStart` on the second instance to the first free channel (e.g. `LEDC_CHANNEL_3` if the first instance uses three channels).  Instances that share the same `timer_num` also share the same frequency and resolution — changing one affects the other.

#### Duty Cycle Control

Channels are zero-indexed in the order the pins were supplied to the constructor.

##### Channel interface (preferred)
```cpp
bool     setDutyChan(uint8_t channel, uint32_t duty, bool update_immediately = true);
uint32_t getDutyChan(uint8_t channel);
bool     setDutyChanPercent(uint8_t channel, float pct, bool update_immediately = true, bool cie = false);
float    getDutyChanPercent(uint8_t channel, bool cie = false);  // cie=true → inverse CIE 1931
bool     setPhaseShiftChan(uint8_t channel, uint32_t phase_shift, bool update_immediately = true);
```

##### Extended (dithered) duty interface

Extended duty values are Q4 fixed point: `dutyExt = duty * 16 + fraction`, full
scale `getMaxDutyExt() == getMaxDuty() << DitherBits`. The 4 fractional bits map
directly onto the hardware dither bits of the LEDC duty register, so a fraction
of `f` lights the extra duty count in `f` of every 16 PWM cycles — effectively 4
extra bits of resolution with no CPU involvement. Fades ramp to the integer part
and latch the fraction when they land.

```cpp
bool     setDutyChanExt(uint8_t channel, uint32_t dutyExt, bool update_immediately = true);
uint32_t getDutyChanExt(uint8_t channel);
bool     fadeChanExt(uint8_t channel, uint32_t targetDutyExt, uint32_t fade_time_ms, bool queue = false);
bool     fadeChanWithCycleLimitExt(uint8_t channel, uint32_t targetDutyExt, uint32_t fade_time_ms,
                                   uint32_t max_cycles, bool queue = false);
void     setDitherEnabled(bool enable);  // default: enabled
bool     isDitherEnabled() const;
```

##### Pin interface (legacy)
```cpp
bool     setDutyPin(uint8_t pin, uint32_t duty, bool update_immediately = true);
uint32_t getDutyPin(uint8_t pin);
bool     analogWrite(uint8_t pin, uint32_t duty);
```

#### Frequency and Period Control
These calls set the pwm frequency. Be aware that, if spread spectrum is enabled, this is the center frequency that the spectrum is spread around
```cpp
bool setFrequency(uint32_t frequency);
uint32_t getFrequency() const;
bool setPeriod(uint32_t period_us);
uint32_t getPeriod() const;
```

#### Information
This interface provides information about the current Esp32HardwarePwm instance
```cpp
uint32_t getMaxDuty() const;
uint8_t getResolution() const;
uint8_t getPinCount() const;
bool isInitialized() const;
```

#### Control Functions
```cpp
void update();
bool start(uint8_t pin);
bool stop(uint8_t pin, uint8_t idle_level = 0);
void startAll();
void stopAll(uint8_t idle_level = 0);
```

#### Hardware Fade

Fade support is installed automatically on first use. The LEDC fade service is
shared globally, so destroying an instance or calling `disableFade()` never
uninstalls it. `disableFade()` only cancels fades owned by that instance;
stopping an in-progress hardware fade is SoC-dependent.

```cpp
bool enableFade();    // enable fades for this instance (called automatically)
void disableFade();   // cancel this instance's fades; leaves the shared service installed

// Immediate fade (resets queue, starts now); queue=true enqueues instead
bool fadeChan(uint8_t channel, uint32_t target_duty, uint32_t fade_time_ms, bool queue = false);
// Worker-generated microfades bounded by max_cycles and 500 ms
bool fadeChanWithCycleLimit(uint8_t channel, uint32_t target_duty, uint32_t fade_time_ms,
                            uint32_t max_cycles, bool queue = false);
// Same but target is a percentage (0.0 – 100.0); cie=true applies CIE 1931 correction
bool fadePercentChan(uint8_t channel, float target_pct, uint32_t fade_time_ms, bool cie = false, bool queue = false);
// Returns true while a hardware fade is in progress
bool isFadingChan(uint8_t channel) const;
```

#### Fade Queue

Each channel has an independent fade-command queue that can chain multiple fades
without application polling. The cycle-limited API stores each top-level command
as one queue entry; FadeWorker generates its duty-interpolated microfades
incrementally, each no longer than 500 ms. When a hardware-safe fade step must
finish early, the worker holds its target until the segment boundary before
continuing the command. The queue depth defaults to `FADE_QUEUE_DEPTH` (10) and
can be changed per-channel at runtime before the queue is filled.

##### Modes

| Mode | Behaviour | Auto-start |
|------|-----------|------------|
| `FIFO` (default) | Entries play once in order; `onQueueEmpty` fires when exhausted | Yes — playback starts on first `fadeChan(..., queue=true)` call |
| `CYCLIC` | Entries loop endlessly back to entry 0; `onCyclicWrap` fires each loop | No — call `startQueue()` after seeding all entries |

##### Queue management

```cpp
void    setQueueMode(uint8_t channel, QueueMode mode);  // FIFO or CYCLIC
QueueMode getQueueMode(uint8_t channel) const;

// Override the auto-start default set by setQueueMode()
void setQueueAutoStart(uint8_t channel, bool autoStart);
bool getQueueAutoStart(uint8_t channel) const;

// Change queue depth (only while queue is empty; default FADE_QUEUE_DEPTH = 10)
bool     setQueueCapacity(uint8_t channel, uint16_t depth);
uint16_t getQueueCapacity(uint8_t channel) const;

uint16_t getQueueEntries(uint8_t channel) const;  // entries currently queued
void     resetQueue(uint8_t channel);            // clear queue, preserve capacity
```

##### Enqueueing and starting

```cpp
// Enqueue a fade: fadeChan/fadePercentChan with queue=true
bool fadeChan(uint8_t channel, uint32_t targetDuty, uint32_t fadeTimeMs, bool queue = false);
bool fadePercentChan(uint8_t channel, float targetPct, uint32_t fadeTimeMs, bool cie = false, bool queue = false);

// Explicitly start a CYCLIC queue (or restart an idle FIFO queue)
bool startQueue(uint8_t channel);
```

##### Callbacks

```cpp
// Fires after every individual fade completes (any mode)
pwm.setOnFadeDoneCallback([](uint8_t ch) { ... });

// Fires when a FIFO queue drains to empty
pwm.setOnQueueEmptyCallback([](uint8_t ch) { ... });

// Fires each time a CYCLIC queue wraps back to entry 0
pwm.setOnCyclicWrapCallback([](uint8_t ch) { ... });
```

##### Example — CYCLIC queue

```cpp
pwm.setQueueMode(1, Esp32HardwarePwm::QueueMode::CYCLIC);
pwm.fadePercentChan(1, 100.0f, 1000, false, true);
pwm.fadePercentChan(1,   0.0f, 1000, false, true);
pwm.fadePercentChan(1,  50.0f, 1000, false, true);
pwm.startQueue(1);  // must be called after seeding; CYCLIC does not auto-start
```

See `samples/FadeQueue_HwPWM` for a complete demonstration of both modes.

## Timing Accuracy

Three independent sources of error affect fade timing.  Understanding them helps
choose the right timer configuration and set realistic expectations.

### 1. Duty-step quantisation (applies to every fade call)

For slow fades (at least one PWM period per duty increment), IDF's time API
would truncate the number of periods per duty step:

```
cycles_per_step = floor(fade_ms × timer_freq_Hz / (1000 × duty_range))
actual_ms       = duty_range × cycles_per_step × 1000 / timer_freq_Hz
```

The library instead calls `ledc_set_fade_step_and_start` with scale 1 and the
nearest integer cycle count. Each channel carries signed requested-minus-selected
time into the next slow segment, after subtracting its configured reload overhead:

```
budget_us       = fade_ms × 1000 − reloadOverheadUs + carried_error_us
cycles_per_step = nearest(budget_us × timer_freq_Hz / (duty_range × 1000000))
carried_error_us = budget_us − selected_hardware_duration_us
```

Cycle counts are clamped to 1..1023. Unachievable timing debt at either limit
is discarded rather than carried indefinitely. Microsecond rounding of the
selected duration introduces at most half a microsecond per segment.
Queue reset/preemption, frequency changes, and reload-overhead changes clear
the timing accumulators. FIFO and CYCLIC playback share the same selection.

No extra segments, interrupts, or timers are added. However, individual segments
can run longer or shorter than requested, with different slopes; there is no
500 ms cap. When not clamped, cumulative model error is about half the final
segment's timing quantum (`duty_range / frequency` seconds), not half one PWM
period. Existing proportional splitting can also lose fractional milliseconds.
This models hardware stepping, not measured wall-clock deadlines.

For example, at 8 kHz/12-bit a 3000 ms full-range fade has five 819-count
segments. Selecting 5 periods for one segment and 6 for four gives a model
duration of 2968.875 ms, instead of IDF truncation's 2559.375 ms. Endpoint
handling and dispatch add overhead on real hardware.

### 1a. Fast fades and hardware limits

When there are fewer requested PWM periods than duty increments, the library
retains `ledc_set_fade_time_and_start`, including IDF's duty-scale selection and
the existing sub-millisecond reload-overhead accumulator. Nearest cycle
selection does not correct this scale-based regime. This includes a 3000 ms
full-range 12-bit fade at 1 kHz: IDF selects scale 1, which can run substantially
longer than requested. Higher scales also have quantisation and endpoint costs.

The slow path reads the live hardware duty and PWM frequency when selecting
cycles. Spread spectrum can subsequently change that frequency during a
segment, so timing accuracy under modulation is not guaranteed. Likewise,
application polling delays, busy task queues and network delivery are not
repaid by this arithmetic correction.

### 2. Queue-reload latency

Intermediate segments now traverse ISR → worker → IDF; logical fade boundaries
add Sming notification dispatch and application execution before starting the
next fade. LEDC timer-edge synchronization still contributes. Neither path has
been measured on this experimental branch; see the timing/calibration notes
above rather than applying the old Sming-only latency estimates.

### Measured results

The following historical table predates the worker and carried nearest-cycle selection. It
was produced by `samples/TimingTest_HwPWM` running a 60 s
fade on an ESP32 (3000 × 20 ms micro-fades for the reload overhead measurement):

| Config       | Quant. error (single 60 s fade) |          | Reload overhead (3000 × 20 ms steps) |              |
|---|---|---|---|---|
|              | deviation        | % of 60 s | total excess   | per step     |
| 1 kHz/10-bit | −665 ms          | −1.11 %   | +8988 ms       | 2996 µs      |
| 4 kHz/10-bit | −154 ms          | −0.26 %   | +5989 ms       | 1996 µs      |
| 4 kHz/13-bit | −613 ms          | −1.02 %   | +2241 ms       |  747 µs      |
| 8 kHz/13-bit | −519 ms          | −0.87 %   | +1214 ms       |  404 µs      |

Key observations:
- **Quantisation error is fade-duration-dependent.**  The 4 kHz/10-bit config
  has the smallest absolute error for a 60 s fade, while 4 kHz/13-bit is worse
  than 4 kHz/10-bit — this is a coincidence of how 60 000 ms × 4000 Hz divides
  into 1023 vs 8191 duty steps.  For a different fade duration the ranking
  can change.
- **Reload overhead scales with timer period, but also with duty resolution.**
  At the same 4 kHz frequency, 13-bit resolution (8191 steps) gives ~750 µs/step
  while 10-bit (1023 steps) gives ~2000 µs/step.  With more duty steps LEDC
  spends fewer timer cycles per step, so the synchronisation wait is a smaller
  fraction of the step duration.  The combined effect means **higher frequency
  and higher bit depth both reduce per-step latency**.
- **Higher frequency always reduces per-step latency**, regardless of bit depth.

### Historical timer-parameter observations (not worker validation)

| Goal | Recommendation |
|---|---|
| Minimal per-step latency for chained micro-fades | Maximise frequency (8 kHz / 13-bit: ~400 µs/step) |
| Minimal quantisation error for a specific fade duration | Run `TimingTest_HwPWM` to find the config where `fade_ms × freq mod duty_levels` is smallest |
| Balance for RGBWW lighting (steps ≥ 20 ms) | 4 kHz / 13-bit: ~750 µs/step, <1.1 % length error |

See `samples/TimingTest_HwPWM` for a hardware benchmark that measures both
effects across multiple configurations in a single run.

## License

This library is provided under the LGPL v2.1 or higher license as part of the Sming Framework Project.

## References

- [ESP-IDF LEDC Documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/ledc.html)
- [ESP32 Technical Reference Manual](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf#ledpwm)
- [Sming Framework](https://github.com/SmingHub/Sming)
