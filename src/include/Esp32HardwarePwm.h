/**
 * @file
 * @brief  ESP32 Hardware PWM (LEDC) driver
 * @author Peter Jakobs http://github.com/pljakobs
 *
 * Sming Framework Project - Open Source framework for high efficiency native ESP8266 development.
 * Created 2015 by Skurydin Alexey
 * http://github.com/SmingHub/Sming
 * All files of the Sming Core are provided under the LGPL v3 license.
 *
 * This library wraps the ESP32 LEDC peripheral to provide hardware PWM with:
 * - Configurable duty resolution (1–20 bits) and frequency
 * - Hardware duty dithering: 4 fractional duty bits (extended Q4 duty API)
 *   smooth the visible low-brightness steps at zero CPU cost
 * - Multiple independent instances with distinct timer configurations
 * - Phase shifting (hpoint) for EMI/noise/power-spike reduction
 * - Spread spectrum modulation
 * - Hardware-accelerated linear fading
 * - Per-channel FIFO and CYCLIC fade queues with automatic sequencing
 * - Split of large-range fades to work around the LEDC step_num ≤ 1023 limit
 * - Configurable per-reload timing compensation (uncalibrated worker default: zero)
 * - Application callbacks: fade-done, queue-empty, cyclic-wrap, queue-error
 */

/** @defgroup esp32_hw_pwm ESP32 Hardware PWM
 *  @brief    ESP32 LEDC hardware PWM driver with fade queue support
 *  @{
 */

#pragma once

#include <cstdint>
#include <cmath>
#include <vector>
#include <driver/ledc.h>
#include <esp_timer.h>
#include <soc/soc_caps.h>
#include <array>
#include <esp_attr.h>
#include <Delegate.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ---------------------------------------------------------------------------
// Per-channel fade queue depth — override before including this header.
// ---------------------------------------------------------------------------
#ifndef FADE_QUEUE_DEPTH
#define FADE_QUEUE_DEPTH 10
#endif

class FadeWorker;

// ---------------------------------------------------------------------------
// Debug level control for Esp32HardwarePwm
// Set HW_PWM_DEBUG via compiler flag (e.g. -DHW_PWM_DEBUG=2) or in component.mk.
// This define is intentionally NOT set here — it only applies to Esp32HardwarePwm.cpp.
//   0 = no logging (default)
//   1 = errors only   (debug_e)
//   2 = errors + info (debug_e, debug_i)
//   3 = full          (debug_e, debug_i, debug_d)
// ---------------------------------------------------------------------------

/**
 * @brief ESP32 Hardware PWM driver wrapping the LEDC peripheral.
 *
 * Provides a channel-indexed interface over the ESP32 LEDC hardware with:
 *
 * **Basic PWM**
 * - Arbitrary duty resolution (1–20 bit) and frequency per timer
 * - Instantaneous duty set (`setDutyChan`) and percentage helpers
 * - Phase shifting (hpoint) per channel — off, auto-distributed, or manual
 * - Spread spectrum modulation for EMI reduction
 *
 * **Hardware fading**
 * - Single-shot linear fades: `fadeChan` / `fadePercentChan`
 * - Automatic splitting of slow large-range fades into <=1023-count segments
 * - Nearest integer cycle selection with signed timing error carried between segments
 *
 * **Fade queue**
 * - Per-channel ring-buffer queue (`fadeChan(..., queue=true)`) in FIFO or CYCLIC mode
 * - FIFO: auto-starts on first entry; fires `onQueueEmpty` when drained
 * - CYCLIC: seeded then started with `startQueue`; fires `onCyclicWrap` on
 *   each loop
 * - Per-reload timing correction (`reloadOverheadUs`) to compensate ISR→task
 *   dispatch latency accumulating over many queued steps
 * - `onFadeDone` callback after every individual fade (including queue steps)
 * - `onQueueError` callback for `QUEUE_FULL` and `SPLIT_DEGRADED` conditions
 *
 * **Safe teardown**
 * - Static ISR/deferred contexts never retain a destroyed instance
 * - `hasPendingCallbacks()` reports pending or executing user notifications
 *
 * Channel index is the 0-based position in the `pins[]` vector passed to the
 * constructor, independent of GPIO number or LEDC hardware channel number.
 *
 * @note RAII — all LEDC resources are released in the destructor.
 * @note Not copyable or movable.
 */
class Esp32HardwarePwm
{
public:
	static constexpr uint8_t BadChannel = 0xff; ///< Invalid PWM channel indicator

	/**
	 * @brief Number of hardware fractional duty (dither) bits.
	 *
	 * The LEDC duty register is Q4 fixed point on every ESP32 variant: its four
	 * least significant bits select in how many out of 16 consecutive PWM
	 * cycles the integer duty is increased by one. The hardware alternates the
	 * duty between N and N+1 with no CPU involvement, giving 4 extra bits of
	 * effective resolution at the low end of the brightness range.
	 */
	static constexpr uint8_t DitherBits = 4;
	static constexpr uint32_t DitherSteps = 1u << DitherBits; ///< Fractional steps per integer duty count

	/**
     * @brief Defines PWM duty cycle percentage (0.0 = off, 100.0 = full on)
     */
	using DutyCycle = float;

	// -----------------------------------------------------------------------
	// Fade queue types
	// -----------------------------------------------------------------------

	enum class QueueMode : uint8_t {
		FIFO,   ///< Queue drains and stops; onQueueEmpty fires when exhausted
		CYCLIC, ///< Playback loops back to entry 0 endlessly; onCyclicWrap fires on each loop
	};

	/** @brief Error codes delivered to the onQueueError callback */
	enum class QueueError : uint8_t {
		QUEUE_FULL,		///< No space in the queue; the fade was not enqueued
		SPLIT_DEGRADED, ///< Fade needed splitting but segments didn't fit; pushed unsplit (timing accuracy reduced)
	};

	// -----------------------------------------------------------------------
	// Configuration types — declared before constructors so they are visible
	// in constructor parameter lists.
	// -----------------------------------------------------------------------

	enum class PhaseShiftMode : uint8_t {
		OFF,	///< No phase shifting
		AUTO,   ///< Automatic phase shifting based on channel index
		MANUAL, ///< Manual phase shifting using provided hpoint values
	};

	enum class SpreadSpectrumMode : uint8_t {
		OFF, ///< Spread spectrum disabled
		ON,  ///< Spread spectrum enabled
	};

	struct PhaseShiftConfig {
		PhaseShiftMode mode = PhaseShiftMode::OFF; ///< Phase shift mode
		std::vector<int> manual_hpoints = {};	  ///< hpoint values for MANUAL mode, one per pin
	};

	struct SpreadSpectrumConfig {
		SpreadSpectrumMode mode = SpreadSpectrumMode::OFF; ///< Spread spectrum mode
		uint8_t WidthPercent = 0;						   ///< Frequency deviation as percentage of base frequency
		uint16_t Subsampling = 0;						   ///< Number of PWM cycles between frequency updates
		uint8_t GateDutyPercent = 30; ///< Brightness gate: the sweep only steps while every lit channel's
									  ///< duty is at or above this percentage of full scale. Divider
									  ///< re-latches can glitch visibly on low-speed timers, and on any
									  ///< timer the sweep amplitude-modulates µs-wide pulses via edge
									  ///< losses — both only visible at low brightness, where the EMI
									  ///< energy is low anyway. 0 = ungated. Applies to all banks.
	};

	struct TimerConfig {
		ledc_mode_t speed_mode = LEDC_LOW_SPEED_MODE;	///< LEDC speed mode
		ledc_timer_bit_t resolution = LEDC_TIMER_10_BIT; ///< Duty resolution in bits
		ledc_timer_t timer_num = LEDC_TIMER_0;			 ///< LEDC timer index
		uint32_t frequency = 1000;						 ///< PWM frequency in Hz
		ledc_clk_cfg_t clk_cfg = LEDC_AUTO_CLK;			 ///< Clock source
	};

	struct Config {
		ledc_channel_t channelStart = LEDC_CHANNEL_0; ///< First LEDC channel to allocate
		TimerConfig timer = {};						  ///< Timer configuration
		PhaseShiftConfig phaseShift = {};			  ///< Phase shift configuration
		SpreadSpectrumConfig spreadSpectrum = {};	 ///< Spread spectrum configuration
	};

	// -----------------------------------------------------------------------
	// Constructors / destructor
	// -----------------------------------------------------------------------

	/**
     * @brief Construct PWM instance with default configuration
     * @param pins Vector of GPIO pins to control
     */
	Esp32HardwarePwm(std::vector<uint8_t>& pins) : Esp32HardwarePwm(pins, Config{})
	{
	}

	/**
     * @brief Construct PWM instance with custom configuration
     * @param pins Vector of GPIO pins to control
     * @param config PWM configuration parameters
     */
	Esp32HardwarePwm(std::vector<uint8_t>& pins, const Config& config);

	/**
     * @brief Destructor - automatically releases all allocated resources
     */
	~Esp32HardwarePwm();

	// Disable copy constructor and assignment operator to prevent resource conflicts
	Esp32HardwarePwm(const Esp32HardwarePwm&) = delete;
	Esp32HardwarePwm& operator=(const Esp32HardwarePwm&) = delete;

	// -----------------------------------------------------------------------
	// Timer / global configuration
	// -----------------------------------------------------------------------

	/** @brief Change PWM frequency for all channels
     * @param frequency New frequency in Hz
     * @return true if successful, false otherwise
     * @note This affects all channels sharing the same timer
     */
	bool setFrequency(uint32_t frequency);

	/** @brief Get current PWM frequency
     * @return Frequency in Hz
     */
	uint32_t getFrequency() const;

	/** @brief Diagnostic: number of spread-spectrum steps applied so far
     * @return Cumulative count of accepted frequency-sweep steps. Sample twice
     *         to derive the step rate and correlate it with observed artefacts
     *         (a frozen brightness gate shows up as a stalled count).
     */
	uint32_t spreadSpectrumStepCount() const
	{
		Guard guard;
		return spectrumSteps_;
	}

	/** @brief Set PWM period in microseconds
     * @param period_us Period in microseconds
     * @return true if successful, false otherwise
     */
	bool setPeriod(uint32_t period_us);

	/** @brief Get PWM period in microseconds
     * @return Period in microseconds
     */
	uint32_t getPeriod() const;

	/** @brief Get maximum duty cycle value
     * @return Maximum duty value based on resolution
     */
	uint32_t getMaxDuty() const;

	/** @brief Get maximum extended duty value (Q4 fixed point)
     * @return getMaxDuty() << DitherBits — full scale of the extended duty range
     * @note Extended duty units carry DitherBits fractional bits in the low
     *       nibble: dutyExt = integerDuty * DitherSteps + fraction.
     */
	uint32_t getMaxDutyExt() const
	{
		return getMaxDuty() << DitherBits;
	}

	/** @brief Enable/disable hardware duty dithering (default: enabled)
     * @note Dithering is free — the LEDC hardware spreads the fractional duty
     *       across 16 PWM cycles. Disabling it makes all extended-duty APIs
     *       round to the nearest integer duty instead; any fraction currently
     *       active on an idle channel is rounded away immediately.
     */
	void setDitherEnabled(bool enable);

	/** @brief Returns true if hardware duty dithering is enabled */
	bool isDitherEnabled() const
	{
		Guard guard;
		return ditherEnabled_;
	}

	/** @brief Get duty resolution in bits
     * @return Resolution in bits (1-20)
     */
	uint8_t getResolution() const;

	/** @brief Get total number of configured channels
     * @return Number of channels
     */
	uint8_t getPinCount() const
	{
		return static_cast<uint8_t>(pins_.size());
	}

	/** @brief Check if PWM instance is properly initialized
     * @return true if initialized, false otherwise
     */
	bool isInitialized() const
	{
		return initialized_;
	}

	/** @brief Apply pending duty changes to all channels
     * @note Only needed when update_immediately was set to false
     * @note Channels with a hardware fade in progress are skipped; latching
     *       them would restart the fade and its completion callback would never fire.
     */
	void update();

	/** @brief Stop PWM output on all channels
     * @param idle_level Level to set pins when stopped (0 or 1)
     */
	void stopAll(bool idle_level = false);

	// -----------------------------------------------------------------------
	// Primary interface — channel-indexed (preferred)
	// Channel index is the 0-based position in the pins[] vector passed to
	// the constructor, independent of GPIO number or LEDC hardware channel.
	// -----------------------------------------------------------------------

	/** @brief Set duty cycle for a channel (absolute value)
     * @param channel Channel index
     * @param duty Duty cycle value (0 to getMaxDuty())
     * @param update_immediately Apply changes immediately (default: true)
     * @return true if successful, false otherwise
     * @note Cancels any fade in flight on the channel and discards its fade queue;
     *       no fade-done or queue-empty callback is fired for the cancelled fade.
     *       On the classic ESP32 (no SOC_LEDC_SUPPORT_FADE_STOP) a running hardware
     *       fade cannot be aborted, only its queue and callbacks are discarded.
     */
	bool setDutyChan(uint8_t channel, uint32_t duty, bool update_immediately = true);

	/** @brief Set duty cycle for a channel in extended (Q4 fixed-point) units
     * @param channel Channel index
     * @param dutyExt Extended duty value (0 to getMaxDutyExt()); the low
     *        DitherBits bits are the hardware-dithered fractional part
     * @param update_immediately Apply changes immediately (default: true)
     * @return true if successful, false otherwise
     * @note Same cancellation semantics as setDutyChan(). With dithering
     *       disabled the value is rounded to the nearest integer duty.
     */
	bool setDutyChanExt(uint8_t channel, uint32_t dutyExt, bool update_immediately = true);

	/** @brief Get duty cycle for a channel (absolute value)
     * @param channel Channel index
     * @return Current duty cycle value (0 to getMaxDuty())
     */
	uint32_t getDutyChan(uint8_t channel);

	/** @brief Get duty cycle for a channel in extended (Q4 fixed-point) units
     * @param channel Channel index
     * @return Current duty including the active dither fraction
     *         (0 to getMaxDutyExt())
     */
	uint32_t getDutyChanExt(uint8_t channel);

	/** @brief Set duty cycle for a channel as a percentage
     * @param channel Channel index
     * @param percentage Duty cycle percentage (0.0 to 100.0)
     * @param update_immediately Apply changes immediately (default: true)
     * @param cie Apply CIE 1931 perceptual correction (default: false)
     * @return true if successful, false otherwise
     */
	bool setDutyChanPercent(uint8_t channel, DutyCycle percentage, bool update_immediately = true, bool cie = false)
	{
		if(percentage < 0.0f) {
			percentage = 0.0f;
		}
		if(percentage > 100.0f) {
			percentage = 100.0f;
		}
		float Y = cie ? cie1931Linear(percentage) : (percentage / 100.0f);
		return setDutyChanExt(channel, static_cast<uint32_t>(roundf(Y * getMaxDutyExt())), update_immediately);
	}

	/** @brief Get duty cycle for a channel as a percentage
     * @param channel Channel index
     * @param cie Return CIE 1931 perceptual percentage (default: false = linear)
     * @return Duty cycle percentage (0.0 to 100.0)
     */
	DutyCycle getDutyChanPercent(uint8_t channel, bool cie = false)
	{
		uint32_t duty = getDutyChanExt(channel);
		uint32_t max_duty = getMaxDutyExt();
		if(max_duty == 0) {
			return 0.0f;
		}
		float Y = static_cast<float>(duty) / max_duty;
		return cie ? cie1931Inverse(Y) : (Y * 100.0f);
	}

	/** @brief Set phase shift for a channel (absolute hpoint value)
     * @param channel Channel index
     * @param phase_shift Phase shift value in PWM resolution counts (0 to getMaxDuty())
     * @param update_immediately Apply changes immediately (default: true)
     * @return true if successful, false otherwise
     */
	bool setPhaseShiftChan(uint8_t channel, uint32_t phase_shift, bool update_immediately = true);

	/** @brief Set phase shift for a channel as a percentage of the PWM period
     * @param channel Channel index
     * @param percentage Phase shift percentage (0.0 = no shift, 100.0 = full period)
     * @param update_immediately Apply changes immediately (default: true)
     * @return true if successful, false otherwise
     */
	bool setPhaseShiftChanPercent(uint8_t channel, DutyCycle percentage, bool update_immediately = true)
	{
		if(percentage < 0.0f) {
			percentage = 0.0f;
		}
		if(percentage > 100.0f) {
			percentage = 100.0f;
		}
		uint32_t phase_shift = static_cast<uint32_t>(percentage * getMaxDuty() / 100.0f);
		return setPhaseShiftChan(channel, phase_shift, update_immediately);
	}

	/** @brief Enable hardware fade functionality
     * @return true if successful, false otherwise
     * @note Called automatically by the constructor; exposed for manual control.
     *       The LEDC fade service is global and remains installed after this
     *       instance is destroyed or fade is disabled.
     */
	bool enableFade();

	/** @brief Disable fades for this instance and abort its pending fades
     * @note Stopping an in-progress hardware fade is SoC-dependent.
     * @note The global LEDC fade service remains installed for other users.
     */
	void disableFade();

	/** @brief Hardware linear fade on a channel (absolute duty target).
	 * @param channel_idx Channel index
	 * @param target_duty Target duty value (0 to getMaxDuty())
	 * @param fade_time_ms Duration in milliseconds
	 * @note Slow fades select the nearest PWM cycle count and carry timing error
	 *       between queued segments. Individual segments can run longer or shorter
	 *       than requested. Fast fades retain IDF scale selection.
	 * @param queue If false (default), resets the queue and starts immediately.
	 *              If true, enqueues the fade for sequential playback.
	 * @return true if started/enqueued successfully
	 */
	bool fadeChan(uint8_t channel_idx, uint32_t target_duty, uint32_t fade_time_ms, bool queue = false);

	/** @brief Hardware linear fade to an extended (Q4 fixed-point) duty target.
	 * @param channel_idx Channel index
	 * @param target_duty_ext Target duty in extended units (0 to getMaxDutyExt())
	 * @param fade_time_ms Duration in milliseconds
	 * @param queue If false (default), replaces any current fade; if true, enqueues
	 * @return true if started/enqueued successfully
	 * @note The hardware ramp runs to the integer part of the target; the
	 *       dither fraction is latched when the fade completes, so fades land
	 *       exactly on the extended-precision level. With dithering disabled
	 *       the target is rounded to the nearest integer duty.
	 */
	bool fadeChanExt(uint8_t channel_idx, uint32_t target_duty_ext, uint32_t fade_time_ms, bool queue = false);

	/** @brief Fade to a target while limiting generated hardware microfades.
	 * @param channel_idx Channel index
	 * @param target_duty Target duty value
	 * @param fade_time_ms Total requested command duration
	 * @param max_cycles Maximum PWM cycles allowed per duty-count change
	 * @param queue If false, replaces any current fade; if true, enqueues the command
	 * @return true if started/enqueued successfully
	 */
	bool fadeChanWithCycleLimit(uint8_t channel_idx, uint32_t target_duty, uint32_t fade_time_ms,
								uint32_t max_cycles, bool queue = false);

	/** @brief Cycle-limited fade to an extended (Q4 fixed-point) duty target.
	 * @param channel_idx Channel index
	 * @param target_duty_ext Target duty in extended units (0 to getMaxDutyExt())
	 * @param fade_time_ms Total requested command duration
	 * @param max_cycles Maximum PWM cycles allowed per duty-count change
	 * @param queue If false, replaces any current fade; if true, enqueues the command
	 * @return true if started/enqueued successfully
	 * @note See fadeChanExt() for how the dither fraction is applied.
	 */
	bool fadeChanWithCycleLimitExt(uint8_t channel_idx, uint32_t target_duty_ext, uint32_t fade_time_ms,
								   uint32_t max_cycles, bool queue = false);

	/** @brief Hardware linear fade on a channel (percentage target).
	 * @param channel_idx Channel index
	 * @param target_pct Target duty as percentage (0.0–100.0)
	 * @param fade_time_ms Duration in milliseconds
	 * @param cie Apply CIE 1931 perceptual correction (default: false)
	 * @param queue If false (default), resets the queue and starts immediately.
	 *              If true, enqueues the fade for sequential playback.
	 * @return true if started/enqueued successfully
	 */
	bool fadePercentChan(uint8_t channel_idx, DutyCycle target_pct, uint32_t fade_time_ms, bool cie = false,
						 bool queue = false)
	{
		if(target_pct < 0.0f) {
			target_pct = 0.0f;
		}
		if(target_pct > 100.0f) {
			target_pct = 100.0f;
		}
		float Y = cie ? cie1931Linear(target_pct) : (target_pct / 100.0f);
		return fadeChanExt(channel_idx, static_cast<uint32_t>(roundf(Y * getMaxDutyExt())), fade_time_ms, queue);
	}

	/** @brief Returns true while a hardware fade is in progress on the given channel */
	bool isFadingChan(uint8_t channel_idx) const;

	// -----------------------------------------------------------------------
	// Fade queue interface
	// -----------------------------------------------------------------------

	/** @brief Set queue mode for a channel.
	 * Must be called before filling the queue. Changing mode while the queue
	 * is running has undefined behaviour.
	 */
	void setQueueMode(uint8_t channel, QueueMode mode);

	/** @brief Get current queue mode for a channel */
	QueueMode getQueueMode(uint8_t channel) const;

	uint16_t getQueueEntries(uint8_t channel) const;

	/** @brief Clear the queue for a channel and reset mode to FIFO.
	 * The currently-running hardware fade (if any) completes normally, but no
	 * further queue entries are started and no callbacks fire afterwards.
	 * Queue capacity is preserved.
	 */
	void resetQueue(uint8_t channel);

	/** @brief Explicitly start a queued sequence.
	 * Must be called after seeding a CYCLIC queue (autoStart=false).  For FIFO
	 * queues with autoStart=true this is normally not needed, but can be used
	 * to restart an idle queue.  Returns false if the queue is empty or the
	 * channel is already fading.
	 */
	bool startQueue(uint8_t channel);

	/** @brief Set the maximum number of entries for a channel's queue.
	 * Can only be changed while the queue is empty.  Returns false if the
	 * queue is not empty or depth is zero.
	 */
	bool setQueueCapacity(uint8_t channel, uint16_t depth);

	/** @brief Get the maximum number of entries for a channel's queue */
	uint16_t getQueueCapacity(uint8_t channel) const;

	/** @brief Override the auto-start behaviour for a channel's queue.
	 * setQueueMode() sets autoStart automatically (true for FIFO, false
	 * for CYCLIC).  Use this to override that default.
	 */
	void setQueueAutoStart(uint8_t channel, bool autoStart);

	/** @brief Returns true if the queue starts automatically on first fadeChan(..., queue=true) call */
	bool getQueueAutoStart(uint8_t channel) const;

	// -----------------------------------------------------------------------
	// Hardware calibration
	// -----------------------------------------------------------------------

	/**
	 * @brief Per-(frequency, resolution) measured reload overhead entry.
	 *
	 * Generated by TimingTest_HwPWM: the measured per-step overhead is the
	 * model value plus the latPerStep residual from the CH1 column:
	 *   overheadUs = model + latPerStep_us   (clamped to 0 if negative)
	 */
	struct CalibrationEntry {
		uint32_t frequency;			 ///< PWM frequency in Hz
		ledc_timer_bit_t resolution; ///< Timer resolution
		uint32_t overheadUs;		 ///< Measured per-reload overhead (µs)
	};

	/**
	 * @brief Install a hardware-measured calibration table.
	 *
	 * When a (frequency, resolution) pair matches an entry, its overheadUs
	 * is used instead of the formula (1500 µs + 1 × period).  Call once
	 * before constructing any Esp32HardwarePwm instance — the pointer is
	 * stored but not copied, so the table must remain valid for the
	 * lifetime of the application.
	 *
	 * @param table  Pointer to CalibrationEntry array
	 * @param count  Number of entries
	 */
	static void setCalibrationTable(const CalibrationEntry* table, size_t count);

	/** @brief Override the per-reload overhead used to correct queued fade durations.
	 * Normally auto-computed as (1 PWM period + DISPATCH_LATENCY_US) by the
	 * constructor and by setFrequency().  Set to 0 to disable correction.
	 * This only disables reload compensation; nearest-cycle selection and its
	 * signed carry remain active for slow fades. Changing it resets both carries.
	 * @param channel Channel index
	 * @param overheadUs Overhead to deduct per reload, in microseconds
	 */
	void setReloadOverheadUs(uint8_t channel, uint32_t overheadUs);

	/** @brief Get the per-reload overhead currently configured for a channel */
	uint32_t getReloadOverheadUs(uint8_t channel) const;

	/** @brief Callback fired after every individual fade completes (even if more are queued) */
	void setOnFadeDoneCallback(Delegate<void(uint8_t)> cb)
	{
		Guard guard;
		onFadeDone_ = cb;
	}

	/** @brief Callback fired when a FIFO queue drains to empty */
	void setOnQueueEmptyCallback(Delegate<void(uint8_t)> cb)
	{
		Guard guard;
		onQueueEmpty_ = cb;
	}

	/** @brief Callback fired each time a CYCLIC queue wraps back to entry 0 */
	void setOnCyclicWrapCallback(Delegate<void(uint8_t)> cb)
	{
		Guard guard;
		onCyclicWrap_ = cb;
	}

	/** @brief Sming-task callback fired when a fadeChan(queue=true) call fails or degrades.
	 *  The callback receives the channel index and the QueueError reason.
	 *  For QUEUE_FULL the fade was not enqueued; for SPLIT_DEGRADED the fade
	 *  was enqueued unsplit (hardware timing accuracy may be reduced).
	 *  Notifications are deferred, including errors from synchronous API calls. */
	void setOnQueueErrorCallback(Delegate<void(uint8_t, QueueError)> cb)
	{
		Guard guard;
		onQueueError_ = cb;
	}

	/** @brief Returns true for unprocessed ISR results or pending/executing
	 *  user notifications belonging to this instance.
	 *
	 *  Use this before deleting the object from task context to ensure no
	 *  outstanding notifications are delivered before teardown. Destruction
	 *  itself safely cancels them; global deferred entries contain no object pointer:
	 *  @code
	 *    if(pwm->hasPendingCallbacks()) {
	 *        System.queueCallback(tryTeardown);  // re-defer
	 *        return;
	 *    }
	 *    delete pwm;
	 *  @endcode
	 */
	bool hasPendingCallbacks() const;
	/** @brief Check pending/executing notifications for one bank-local channel. */
	bool hasPendingCallbacks(uint8_t channel) const;

	/** @brief Latch only this channel's staged duty/phase write, never an active fade. */
	bool updateChan(uint8_t channel);

	// -----------------------------------------------------------------------
	// Legacy interface — GPIO-pin-indexed (use channel interface for new code)
	// -----------------------------------------------------------------------

	/** @brief Set PWM duty cycle for a specific pin (legacy pin-indexed interface)
     * @param pin GPIO pin number
     * @param duty Duty cycle value (0 to getMaxDuty())
     * @param update_immediately Apply changes immediately (default: true)
     * @return true if successful, false otherwise
     */
	bool setDutyPin(uint8_t pin, uint32_t duty, bool update_immediately = true)
	{
		int idx = getPinIndex(pin);
		if(idx < 0) {
			return false;
		}
		return setDutyChan((uint8_t)idx, duty, update_immediately);
	}

	/** @brief Get PWM duty cycle for a specific pin (legacy pin-indexed interface)
     * @param pin GPIO pin number
     * @return Current duty cycle value
     */
	uint32_t getDutyPin(uint8_t pin)
	{
		int idx = getPinIndex(pin);
		if(idx < 0) {
			return 0;
		}
		return getDutyChan((uint8_t)idx);
	}

	/** @brief Arduino-style analogWrite (legacy)
     * @param pin GPIO pin number
     * @param duty Duty cycle value
     * @return true if successful, false otherwise
     */
	bool analogWrite(uint8_t pin, uint32_t duty)
	{
		return setDutyPin(pin, duty);
	}

	/** @brief Start PWM output on a specific pin (legacy)
     * @param pin GPIO pin number
     * @return true if successful, false otherwise
     */
	bool start(uint8_t pin);

	/** @brief Stop PWM output on a specific pin (legacy)
     * @param pin GPIO pin number
     * @param idle_level Level to set pin when stopped (0 or 1)
     * @return true if successful, false otherwise
     */
	bool stop(uint8_t pin, bool idle_level = false);

	/** @brief Start PWM output on all pins (legacy) */
	void startAll();

private:
	friend class FadeWorker;

	static void lock();
	static void unlock();
	struct Guard {
		Guard() { lock(); }
		~Guard() { unlock(); }
	};
	void notify(uint8_t channel, uint8_t kind);
	uint32_t instanceId_ = 0;
	uint32_t callbacksInFlight_ = 0;
	struct ChannelState {
		uint32_t generation = 0;
		uint32_t callbacksInFlight = 0;
		int64_t deadlineUs = 0;
		bool notifyCompletion = false;
		bool awaitingDispatch = false;
		bool dispatching = false;
		bool updatePending = false;
	};
	std::vector<ChannelState> states_;
	/** @brief Internal: enqueue a fade (absolute duty). Used by fadeChan(). */
	bool queueDutyChan(uint8_t channel, uint32_t targetDuty, uint32_t fadeTimeMs, uint32_t maxCycles = 0,
					   uint8_t targetFrac = 0);

	struct FadeEntry {
		uint32_t targetDuty;
		uint32_t fadeTimeMs;
		bool isPartial = false; ///< True for intermediate segments of a split long-range fade
		uint32_t maxCycles = 0;
		uint8_t targetFrac = 0; ///< Dither fraction latched when this entry's fade completes
	};

	struct ChannelFadeQueue {
		std::vector<FadeEntry> entries; ///< Ring-buffer storage (size = queue capacity)
		uint16_t head = 0;				///< Next entry to consume
		uint16_t tail = 0;				///< Next free write slot
		uint16_t count = 0;				///< FIFO: decrements on pop; CYCLIC: fixed after seeding
		uint16_t cycleLen = 0;			///< CYCLIC: number of entries in the cycle
		QueueMode mode = QueueMode::FIFO;
		bool autoStart = true; ///< If true, playback starts on first fadeChan(queue=true); false requires startQueue()
		uint32_t reloadOverheadUs = 0;	 ///< Per-reload overhead subtracted from each step (µs)
		int32_t carryUs = 0;			   ///< Sub-ms accumulator for reload overhead correction
		int64_t quantCarryUs = 0;		   ///< Signed requested-minus-selected hardware time, in microseconds
		bool activeIsIntermediate = false; ///< True when the executing entry is a partial (intermediate) split segment
		bool workerFadeActive = false;
		uint32_t workerStartDuty = 0;
		uint32_t workerTargetDuty = 0;
		uint32_t workerDurationMs = 0;
		uint32_t workerMaxCycles = 0;
		int64_t workerStartUs = 0;
		int64_t workerHoldUntilUs = 0;
	};

	struct PinConfig {
		uint8_t gpioPin = 0;					 ///< GPIO pin number
		ledc_channel_t channel = LEDC_CHANNEL_0; ///< LEDC hardware channel
		uint32_t currentDuty = 0;				 ///< Last duty value written
		uint32_t targetDuty = 0;				 ///< Target duty for in-progress fade
		uint8_t dutyFrac = 0;					 ///< Dither fraction currently in the hardware duty register
		uint8_t targetFrac = 0;					 ///< Dither fraction to latch when the current fade completes
		int hpoint = 0;							 ///< Phase shift hpoint
		bool isActive = false;					 ///< True when channel is running
		bool configured = false;
	};

	TimerConfig timer_;
	SpreadSpectrumConfig spreadSpectrum_;
	int64_t nextSpectrumUs_ = 0;
	uint32_t spectrumIntervalUs_ = 0;
	int32_t spectrumOffset_ = 0; ///< Current sweep offset from the base frequency, in Hz
	int8_t spectrumDir_ = 1;	 ///< Current sweep direction (+1 up, -1 down)
	uint32_t spectrumSteps_ = 0; ///< Diagnostic: number of applied spread-spectrum steps
	bool spectrumGateOpen_ = false; ///< Brightness-gate hysteresis state (spread-spectrum sweep)
	PhaseShiftConfig phaseShift_;
	std::vector<PinConfig> pins_;
	std::vector<ChannelFadeQueue> fadeQueues_;

	bool initialized_ = false;
	bool timerConfigured_ = false;
	bool fadeEnabled_ = false;
	bool ditherEnabled_ = true; ///< Hardware duty dithering (4 fractional bits), free on all SoCs

	// Per-channel fade-done flags, set from LEDC fade callback (ISR-safe)
	std::array<bool, SOC_LEDC_CHANNEL_NUM> fadeDone_{};

	// Application-level callbacks
	Delegate<void(uint8_t)> onFadeDone_;
	Delegate<void(uint8_t)> onQueueEmpty_;
	Delegate<void(uint8_t)> onCyclicWrap_;
	Delegate<void(uint8_t, QueueError)> onQueueError_;

	/**
     * @brief Initialize PWM instance
     * @param pins Array of GPIO pins
     * @param pin_count Number of pins
     * @return true if successful, false otherwise
     */
	bool initialize();

	int getPinIndex(uint8_t gpioPin) const
	{
		for(size_t i = 0; i < pins_.size(); ++i) {
			if(pins_[i].gpioPin == gpioPin) {
				return (int)i;
			}
		}
		return -1;
	}

	/**
     * @brief Get channel info for a specific pin
     * @param pin GPIO pin number
     * @return Pointer to channel info, or nullptr if pin not found
     */
	PinConfig* getPinConfig(uint8_t gpioPin)
	{
		for(auto& pin : pins_) {
			if(pin.gpioPin == gpioPin) {
				return &pin;
			}
		}
		return nullptr;
	}

	/**
     * @brief Calculate hpoint for phase shifting 
	 *        this calculates hpoits such that n channels
	 *        are evenly distributed across the PWM period
     * @param channel_index Index of the channel
     * @return Calculated hpoint value
     */
	int calculateHpoint(uint8_t channel_index) const
	{
		uint32_t max_duty = getMaxDuty();
		return (int)(max_duty * channel_index) / pins_.size();
	};

	/**
     * @brief Start spread spectrum modulation
     * @param frequency Center frequency in Hz
     * @param config Spread spectrum configuration
     * @return true if successful, false otherwise
     **/
	bool setupSpreadSpectrum(int frequency, SpreadSpectrumConfig& config);

	/**
     * @brief Advance spread spectrum modulation by one step
     *
     * The base frequency is swept through [base - width, base + width] as a
     * jittered triangular ramp with a bounded per-step delta
     * (stepSpectrumFrequencySweep()).
     *
     * Hardware testing (classic ESP32) showed two low-duty artefacts:
     * re-latching the divider of a *running* low-speed timer can make a
     * channel miss its equality-matched turn-off compare and emit a
     * full-brightness PWM cycle; and on any timer — including high-speed
     * timers with their TRM-documented glitch-free changeover — the sweep
     * itself amplitude-modulates the light when pulses are only microseconds
     * wide, because a frequency-dependent fraction of each pulse is lost to
     * switching edges (visible as ripple at the triangle traversal period).
     * Both artefacts are only *visible* at low brightness, where the LED
     * current — and with it the EMI energy worth spreading — is low anyway.
     *
     * The sweep is therefore gated on brightness on every bank
     * (updateSpectrumGate()). Below the gate it freezes in place — no step and
     * no return-to-base — and resumes from the frozen offset once every lit
     * channel qualifies again.
     *
     * Steps are deferred while a hardware fade is active on this instance,
     * while a staged duty write awaits update(), or (classic ESP32) while a
     * previous duty latch (conf1.duty_start) is still pending on any owned
     * channel.
     */
	void handleSpreadSpectrum();

	/**
     * @brief Spread-spectrum step: bounded triangular sweep of the timer frequency.
     *
     * After each accepted frequency change, duty + hpoint (+ dither fraction)
     * are unconditionally re-staged and re-latched on all idle channels.
     */
	void stepSpectrumFrequencySweep();

	/**
     * @brief Update and query the sweep brightness gate (all banks).
     *
     * The gate is open while every lit channel (duty > 0, dither +1 included)
     * is at or above GateDutyPercent of full scale; fully-off channels do not
     * hold it closed, but when nothing is lit the gate stays closed. ±2
     * percentage points of hysteresis (opens at >= gate+2, closes at < gate-2)
     * prevent a duty hovering at the threshold from toggling the sweep.
     *
     * @return true when the sweep may step
     */
	bool updateSpectrumGate();

	/**
     * @brief Unconditionally re-stage and re-latch duty + hpoint (+ dither
     *        fraction) on all idle channels after a timer frequency change.
     *
     * Channels with a staged write awaiting update() are re-staged with their
     * identical pending values but not latched. Fading channels are skipped.
     */
	void reapplyDutyAfterFrequencyChange();

	// Fade callback registered with ledc_cb_register per channel — runs in ISR context
	static bool IRAM_ATTR fadeDoneCallback(const ledc_cb_param_t* param, void* arg);

	// Dequeue the head entry from a FIFO queue (advances head, decrements count)
	FadeEntry dequeueFifo(ChannelFadeQueue& q);

	// Start the next fade from the queue; returns false if queue empty
	bool startNextFade(uint8_t channel_idx);
	bool startWorkerFadeSegment(uint8_t channel_idx);

	// Cancel any in-flight or queued fade on a channel (hardware fade, steady hold, pending callback)
	void abortFadeChan(uint8_t channel_idx);

	// Raw LEDC hardware fade — used by startNextFade only; bypasses queue and split logic
	bool fadeHwChan(uint8_t channel_idx, uint32_t target_duty, uint32_t fade_time_ms);

	// Split an extended (Q4) duty into integer duty and dither fraction,
	// applying max-duty clamping and dither-disabled rounding.
	void splitDutyExt(uint32_t dutyExt, uint32_t& duty, uint8_t& frac) const;

	// Latch the pending dither fraction after a fade lands on its integer target.
	// Re-arms a safe single-point duty configuration first so the latch cannot
	// replay the completed ramp. Called by the FadeWorker on fade completion.
	void applyTargetFraction(uint8_t channel);

	// -----------------------------------------------------------------
	// CIE 1931 perceptual correction
	// Maps a perceptual lightness percentage (0–100) to a linear
	// duty cycle value using the standard CIE 1931 formula:
	//   L <= 8  →  Y = L / 902.3
	//   L  > 8  →  Y = ((L + 16) / 116)^3
	// -----------------------------------------------------------------
	static float cie1931Linear(float L)
	{
		if(L <= 0.0f) {
			return 0.0f;
		}
		if(L >= 100.0f) {
			return 1.0f;
		}
		if(L <= 8.0f) {
			return L / 902.3f;
		}
		float t = (L + 16.0f) / 116.0f;
		return t * t * t;
	}

	// CIE 1931 inverse: maps linear duty fraction Y (0–1) back to perceptual
	// lightness L (0–100).  Inverse of cie1931Linear.
	//   Y <= 0.008856  →  L = 903.3 × Y
	//   Y  > 0.008856  →  L = 116 × ∛Y − 16
	static float cie1931Inverse(float Y)
	{
		if(Y <= 0.0f) {
			return 0.0f;
		}
		if(Y >= 1.0f) {
			return 100.0f;
		}
		if(Y <= 0.008856f) {
			return Y * 903.3f;
		}
		return 116.0f * cbrtf(Y) - 16.0f;
	}
};

/** @} */
