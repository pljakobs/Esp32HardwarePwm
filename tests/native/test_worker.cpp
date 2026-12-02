#include "stubs/sdk.h"
#include <algorithm>
#include <array>
#define private public
#include "../../src/include/Esp32HardwarePwm.h"
#include "../../src/FadeWorker.h"
#undef private
#include <iostream>

using Pwm = Esp32HardwarePwm;
static void poll() { FadeWorker::service(); }
static void drain()
{
	for(int i = 0; i < 100; ++i) {
		poll();
		if(Mock::callbacks.empty()) return;
		Mock::dispatch();
	}
	assert(false);
}
static void unlocked() { assert(Mock::locks == 0); }

int main()
{
	std::vector<uint8_t> pins{4};
	Pwm::Config config;
	config.timer.resolution = LEDC_TIMER_12_BIT;
	config.timer.frequency = 8000;
	{
		Mock::timerCreateError = ESP_ERR_INVALID_STATE;
		Pwm pwm(pins, config);
		assert(pwm.isInitialized() && Mock::tasks == 1 && Mock::timers == 0);
#ifdef HWPWM_SERVICE_CORE
		assert(Mock::workerCore == HWPWM_SERVICE_CORE);
#else
		assert(Mock::workerCore == -1);
#endif
		poll();
		assert(Mock::timers == 0);
		Mock::timerCreateError = ESP_OK;
		poll();
		assert(Mock::timers == 1);
		assert(pwm.fadeChan(0, 100, 10));
		assert(pwm.fadeChan(0, 200, 10, true));
		const auto noCallbackStarts = Mock::starts;
		Mock::complete(0, 0);
		poll();
		assert(Mock::callbacks.empty() && Mock::starts == noCallbackStarts + 1);
		assert(pwm.isFadingChan(0));
		Mock::complete(0, 0);
		poll();
		assert(Mock::callbacks.empty() && !pwm.isFadingChan(0));
		assert(!pwm.hasPendingCallbacks());

		// RGBWWLed keeps publishing the final duty and calling update() after a fade.
		// LEDC retains the ramp registers, so an idle update must not restart it.
		pwm.setDutyChan(0, 256);
		assert(pwm.fadeChanWithCycleLimit(0, 0, 500, 1023));
		Mock::now += 500000;
		Mock::complete(0, 0);
		poll();
		assert(!pwm.isFadingChan(0) && pwm.getDutyChan(0) == 0);
		const auto replays = Mock::fadeReplays;
		for(int i = 0; i < 10; ++i) {
			assert(pwm.setDutyChan(0, 0, false));
			pwm.update();
		}
		assert(Mock::fadeReplays == replays);
		auto updates = Mock::dutyUpdates;
		assert(pwm.setDutyChan(0, 100, false));
		assert(Mock::dutyUpdates == updates);
		pwm.update();
		assert(Mock::dutyUpdates == ++updates);
		pwm.update();
		assert(Mock::dutyUpdates == updates);
		assert(pwm.setPhaseShiftChan(0, 50, false));
		assert(Mock::dutyUpdates == updates);
		pwm.update();
		assert(Mock::dutyUpdates == ++updates);
		assert(pwm.setDutyChan(0, 200, false));
		assert(pwm.setDutyChan(0, 200, true));
		assert(Mock::dutyUpdates == ++updates);
		pwm.update();
		assert(Mock::dutyUpdates == updates);

		// Starting a ramp supersedes any duty write that was not yet latched.
		assert(pwm.setDutyChan(0, 300, false));
		assert(pwm.fadeChanWithCycleLimit(0, 0, 500, 1023));
		pwm.update();
		assert(Mock::dutyUpdates == updates);
		Mock::now += 500000;
		Mock::complete(0, 0);
		poll();
		pwm.update();
		assert(Mock::fadeReplays == replays && Mock::dutyUpdates == updates);

		// Cycle-limited commands are retained as one intake entry and expanded
		// by the worker. A one-count slow fade is timed with a worker-owned hold.
		assert(pwm.setFrequency(16000));
		pwm.setDutyChan(0, 0);
		Mock::now = 100;
		int limitedDone = 0;
		pwm.setOnFadeDoneCallback([&](uint8_t) { unlocked(); ++limitedDone; });
		const auto limitedStarts = Mock::starts;
		assert(pwm.fadeChanWithCycleLimit(0, 1, 1000, 1023));
		assert(pwm.getQueueEntries(0) == 0 && pwm.isFadingChan(0));
		Mock::now += 500000;
		poll();
		assert(Mock::starts == limitedStarts + 1 && Mock::target[0][0] == 1);
		Mock::now += 63000;
		Mock::complete(0, 0);
		poll();
		assert(pwm.isFadingChan(0) && Mock::callbacks.empty());
		Mock::now += 437000;
		poll();
		drain();
		assert(limitedDone == 1 && !pwm.isFadingChan(0));

		assert(pwm.setFrequency(8000));
		pwm.setDutyChan(0, 0);
		const auto distributedStarts = Mock::starts;
		assert(pwm.fadeChanWithCycleLimit(0, 4095, 2000, 1023));
		assert(pwm.getQueueEntries(0) == 0 && Mock::target[0][0] == 1023);
		for(uint32_t expectedTarget : {2047U, 3071U, 4095U}) {
			Mock::now += 500000;
			Mock::complete(0, 0);
			poll();
			assert(Mock::target[0][0] == expectedTarget);
		}
		Mock::now += 500000;
		Mock::complete(0, 0);
		poll();
		drain();
		assert(Mock::starts == distributedStarts + 4 && limitedDone == 2);

		pwm.setDutyChan(0, 0);
		assert(pwm.fadeChanWithCycleLimit(0, 4095, 2000, 1023));
		pwm.resetQueue(0);
		assert(pwm.isFadingChan(0));
		Mock::now += 500000;
		Mock::complete(0, 0);
		poll();
		assert(!pwm.isFadingChan(0) && Mock::callbacks.empty() && limitedDone == 2);
		pwm.setOnFadeDoneCallback({});

		int emptyOnly = 0;
		pwm.setOnQueueEmptyCallback([&](uint8_t) { unlocked(); ++emptyOnly; });
		assert(pwm.fadeChan(0, 300, 10));
		assert(pwm.fadeChan(0, 400, 10, true));
		const auto emptyOnlyStarts = Mock::starts;
		Mock::complete(0, 0);
		poll();
		assert(Mock::callbacks.empty() && Mock::starts == emptyOnlyStarts + 1);
		Mock::complete(0, 0);
		poll();
		assert(!Mock::callbacks.empty());
		drain();
		assert(emptyOnly == 1);

		int done = 0, empty = 0;
		pwm.setOnQueueEmptyCallback({});
		pwm.setOnFadeDoneCallback([&](uint8_t) { unlocked(); ++done; assert(pwm.hasPendingCallbacks()); });
		pwm.setOnQueueEmptyCallback([&](uint8_t) { unlocked(); ++empty; assert(pwm.hasPendingCallbacks()); });
		pwm.setDutyChan(0, 0);
		// Exercise the real ISR callback concurrently with task-side signal
		// snapshots. The native portMUX mock is an actual cross-thread mutex.
		auto signalIrq = Mock::irq[0][0];
		auto signalArg = Mock::arg[0][0];
		std::thread signalProducer([=] {
			for(uint32_t i = 0; i < 10000; ++i) {
				ledc_cb_param_t param{0, 0, (i & 1) ? 100U : 200U};
				assert(signalIrq(&param, signalArg));
			}
		});
		std::thread signalConsumer([] {
			for(int i = 0; i < 10000; ++i) {
				auto snapshot = FadeWorker::takeSignal(0, 0);
				if(snapshot.pending) {
					assert(snapshot.index == 0);
					assert(snapshot.duty == 100 || snapshot.duty == 200);
				}
			}
		});
		signalProducer.join();
		signalConsumer.join();
		assert(Mock::isrNotifications > 0 && Mock::lastIsrWoken);
		FadeWorker::clearSignal(0, 0);
		assert(pwm.getReloadOverheadUs(0) == 0);
		assert(pwm.fadeChan(0, 4095, 3000));
		assert(pwm.getQueueEntries(0) == 4);
		for(int i = 0; i < 4; ++i) {
			Mock::complete(0, 0);
			poll();
			assert(done == 0 && Mock::callbacks.empty());
		}
		assert(pwm.fadeChan(0, 100, 10, true));
		Mock::complete(0, 0);
		poll();
		assert(pwm.hasPendingCallbacks());
		const auto starts = Mock::starts;
		poll();
		assert(Mock::starts == starts); // Logical barrier waits for Sming.
		Mock::dispatch();
		assert(done == 1 && empty == 0 && Mock::starts == starts + 1);
		Mock::complete(0, 0);
		drain();
		assert(done == 2 && empty == 1 && !pwm.hasPendingCallbacks());

		// Hold expiration does not need Sming. Failed notifications retry.
		assert(pwm.fadeChan(0, 100, 25));
		assert(pwm.isFadingChan(0));
		Mock::now += 24999;
		poll();
		assert(pwm.isFadingChan(0));
		Mock::rejectPosts = true;
		Mock::now += 1;
		poll();
		assert(!pwm.isFadingChan(0) && pwm.hasPendingCallbacks());
		assert(Mock::callbacks.empty());
		for(int i = 0; i < 5; ++i) poll();
		Mock::rejectPosts = false;
		drain();
		assert(done == 3 && empty == 2);
		assert(pwm.fadeChan(0, 100, 0));
		drain();
		assert(done == 4 && empty == 3);
		--done;
		--empty;

		// An old hardware ISR must not terminate a replacement hold.
		assert(pwm.fadeChan(0, 200, 10));
		auto savedIrq = Mock::irq[0][0];
		auto savedArg = Mock::arg[0][0];
		assert(pwm.fadeChan(0, 100, 20));
		ledc_cb_param_t stale{0, 0, 200};
		savedIrq(&stale, savedArg);
		poll();
		assert(pwm.isFadingChan(0));
		pwm.setDutyChan(0, 100);
		drain();
		assert(!pwm.hasPendingCallbacks());

		// Reentrant enqueue is sequenced after onFadeDone returns.
		pwm.setOnFadeDoneCallback([&](uint8_t) {
			unlocked();
			if(++done == 4) {
				const auto before = Mock::starts;
				assert(pwm.fadeChan(0, 300, 10, true));
				assert(before == Mock::starts);
			}
		});
		assert(pwm.fadeChan(0, 200, 10));
		Mock::complete(0, 0);
		drain();
		assert(Mock::target[0][0] == 300);
		Mock::complete(0, 0);
		drain();
		assert(done == 5 && empty == 3);

		// Clear invalidates the old continuation/empty notification.
		pwm.setOnFadeDoneCallback([&](uint8_t) { unlocked(); pwm.resetQueue(0); });
		assert(pwm.fadeChan(0, 400, 10));
		assert(pwm.fadeChan(0, 500, 10, true));
		Mock::complete(0, 0);
		drain();
		assert(!pwm.isFadingChan(0) && pwm.getQueueEntries(0) == 0 && empty == 3);

		// Replacement from a callback starts exactly once.
		pwm.setOnFadeDoneCallback([&](uint8_t) { unlocked(); pwm.fadeChan(0, 600, 10); });
		assert(pwm.fadeChan(0, 450, 10));
		assert(pwm.fadeChan(0, 550, 10, true));
		const auto before = Mock::starts;
		Mock::complete(0, 0);
		drain();
		assert(Mock::target[0][0] == 600 && Mock::starts == before + 1);
		pwm.setDutyChan(0, 600);
		drain();
		assert(!pwm.hasPendingCallbacks());

		// Capacity/degradation and errors run without the mutex.
		int degraded = 0, full = 0;
		pwm.setOnQueueErrorCallback([&](uint8_t, Pwm::QueueError e) {
			unlocked();
			e == Pwm::QueueError::QUEUE_FULL ? ++full : ++degraded;
		});
		assert(pwm.setQueueCapacity(0, 1));
		pwm.setQueueAutoStart(0, false);
		assert(pwm.fadeChan(0, 4095, 3000, true));
		assert(!pwm.fadeChan(0, 0, 3000, true));
		drain();
		assert(degraded == 1 && full == 1);
		pwm.resetQueue(0);

		// Cyclic wrapping remains ordered with logical completions.
		pwm.setOnFadeDoneCallback([&](uint8_t) { unlocked(); ++done; });
		int wraps = 0;
		pwm.setOnCyclicWrapCallback([&](uint8_t) { unlocked(); ++wraps; });
		pwm.setQueueMode(0, Pwm::QueueMode::CYCLIC);
		assert(pwm.fadeChan(0, 700, 10, true));
		assert(pwm.startQueue(0));
		drain();
		assert(wraps == 1);
		Mock::complete(0, 0);
		drain();
		assert(wraps == 2 && pwm.isFadingChan(0)); // Next cycle is a hold.
		pwm.disableFade();
		drain();
		assert(!pwm.isFadingChan(0));
		assert(pwm.enableFade());

		// Calibration/setter semantics remain explicit and reset carries.
		pwm.setReloadOverheadUs(0, 123);
		assert(pwm.getReloadOverheadUs(0) == 123);
		const Pwm::CalibrationEntry table[] = {{8000, LEDC_TIMER_12_BIT, 321}};
		Pwm::setCalibrationTable(table, 1);
		assert(pwm.setFrequency(8000));
		assert(pwm.getReloadOverheadUs(0) == 321);
		Pwm::setCalibrationTable(nullptr, 0);

		// A second independent instance uses the same worker and timer.
		auto otherConfig = config;
		otherConfig.channelStart = 1;
		otherConfig.timer.timer_num = 1;
		Pwm other(pins, otherConfig);
		assert(Mock::tasks == 1 && Mock::timers == 1);
		int otherDone = 0;
		other.setOnFadeDoneCallback([&](uint8_t) { unlocked(); ++otherDone; });
		assert(other.fadeChan(0, 100, 10));
		Mock::complete(0, 1);
		drain();
		assert(otherDone == 1);
		// Public mutations and the actual worker service serialize concurrently.
		std::thread worker([] { for(int i = 0; i < 1000; ++i) poll(); });
		for(int i = 0; i < 1000; ++i) {
			other.setDutyChan(0, i % 100);
			other.setQueueCapacity(0, 5);
			other.getQueueEntries(0);
		}
		worker.join();
	}
	drain();
	// Shared-bank clients only flush and observe their own channels.
	{
		std::vector<uint8_t> sharedPins{4, 5};
		Pwm bank(sharedPins, config);
		assert(bank.isInitialized());
		auto updates = Mock::dutyUpdates;
		assert(bank.setDutyChan(0, 100, false));
		assert(bank.setDutyChan(1, 200, false));
		assert(bank.updateChan(0));
		assert(Mock::dutyUpdates == updates + 1);
		assert(bank.states_[1].updatePending);
		assert(bank.updateChan(0));
		assert(Mock::dutyUpdates == updates + 1);
		assert(bank.updateChan(1));
		assert(Mock::dutyUpdates == updates + 2);
		assert(!bank.updateChan(2));
		int completed = 0;
		bank.setOnFadeDoneCallback([&](uint8_t channel) {
			unlocked();
			assert(channel == 0);
			// Cancellation changes generation, not execution ownership.
			bank.resetQueue(0);
			assert(bank.hasPendingCallbacks(0));
			assert(!bank.hasPendingCallbacks(1));
			assert(bank.hasPendingCallbacks());
			++completed;
		});
		bank.setOnQueueEmptyCallback([&](uint8_t channel) {
			unlocked();
			assert(channel == 0 && bank.hasPendingCallbacks(0));
			assert(!bank.hasPendingCallbacks(1));
		});
		assert(bank.fadeChan(0, 300, 10));
		Mock::complete(0, 0);
		assert(bank.hasPendingCallbacks(0) && !bank.hasPendingCallbacks(1));
		poll();
		assert(bank.hasPendingCallbacks(0) && !bank.hasPendingCallbacks(1));
		drain();
		assert(completed == 1 && !bank.hasPendingCallbacks());
		// Old-generation notifications cannot affect a replacement assignment.
		assert(bank.fadeChan(0, 400, 10));
		Mock::complete(0, 0);
		poll();
		bank.resetQueue(0);
		assert(bank.setDutyChan(0, 0));
		drain();
		assert(completed == 1 && !bank.hasPendingCallbacks(0));
		assert(bank.getDutyChan(1) == 200);
		// Queue-empty callbacks also retain their channel identity while executing.
		bank.setOnFadeDoneCallback({});
		assert(bank.fadeChan(0, 500, 10));
		Mock::complete(0, 0);
		drain();
		assert(!bank.hasPendingCallbacks());
	}
	drain();
	// Hardware duty dithering: Q4 fractional duty bits merged into the duty register.
	{
		Pwm dither(pins, config); // 12-bit → maxDuty 4095
		assert(dither.isInitialized() && dither.isDitherEnabled());
		assert(dither.getMaxDutyExt() == (dither.getMaxDuty() << Pwm::DitherBits));

		// Static set: integer part through the driver, fraction via the register merge.
		const auto fracWrites = Mock::fracWrites;
		assert(dither.setDutyChanExt(0, (100u << 4) | 5u));
		assert(Mock::duty[0][0] == 100 && Mock::dutyFrac[0][0] == 5);
		assert(Mock::fracWrites == fracWrites + 1);
		assert(dither.getDutyChan(0) == 100);
		assert(dither.getDutyChanExt(0) == ((100u << 4) | 5u));

		// Unchanged extended duty is a no-op; a fraction-only change latches.
		auto updates = Mock::dutyUpdates;
		assert(dither.setDutyChanExt(0, (100u << 4) | 5u));
		assert(Mock::dutyUpdates == updates);
		assert(dither.setDutyChanExt(0, (100u << 4) | 9u));
		assert(Mock::dutyUpdates == updates + 1 && Mock::dutyFrac[0][0] == 9);

		// The plain integer API clears any active fraction.
		assert(dither.setDutyChan(0, 100));
		assert(Mock::duty[0][0] == 100 && Mock::dutyFrac[0][0] == 0);

		// Full scale cannot dither above the maximum duty.
		assert(dither.setDutyChanExt(0, dither.getMaxDutyExt() + 13));
		assert(Mock::duty[0][0] == 4095 && Mock::dutyFrac[0][0] == 0);

		// A phase-shift write rewrites the register; the fraction is restored.
		assert(dither.setDutyChanExt(0, (100u << 4) | 5u));
		assert(dither.setPhaseShiftChan(0, 10));
		assert(Mock::dutyFrac[0][0] == 5);

		// Fades ramp to the integer target and latch the fraction on landing.
		dither.setDutyChan(0, 0);
		assert(dither.fadeChanExt(0, (200u << 4) | 7u, 10));
		assert(Mock::target[0][0] == 200 && Mock::dutyFrac[0][0] == 0);
		Mock::complete(0, 0);
		poll();
		assert(!dither.isFadingChan(0));
		assert(Mock::duty[0][0] == 200 && Mock::dutyFrac[0][0] == 7);
		assert(dither.getDutyChanExt(0) == ((200u << 4) | 7u));
		// Latching the fraction re-armed a single-point duty config: later
		// idle updates must not replay the completed ramp.
		const auto replays = Mock::fadeReplays;
		dither.update();
		assert(Mock::fadeReplays == replays);

		// Low end, where the steps are visible: land one dither step above 1.
		dither.setDutyChan(0, 0);
		assert(dither.fadeChanWithCycleLimitExt(0, (1u << 4) | 4u, 100, 1023));
		assert(Mock::target[0][0] == 1);
		Mock::now += 100000;
		Mock::complete(0, 0);
		poll();
		assert(!dither.isFadingChan(0));
		assert(Mock::duty[0][0] == 1 && Mock::dutyFrac[0][0] == 4);

		// Fraction-only "fade" holds the integer duty and latches at the deadline.
		assert(dither.fadeChanExt(0, (1u << 4) | 9u, 50));
		assert(dither.isFadingChan(0) && Mock::dutyFrac[0][0] == 4);
		Mock::now += 50000;
		poll();
		assert(!dither.isFadingChan(0) && Mock::dutyFrac[0][0] == 9);

		// Disabling dithering rounds the active fraction away (9/16 rounds up)
		// and makes extended values round to the nearest integer duty.
		dither.setDitherEnabled(false);
		assert(!dither.isDitherEnabled());
		assert(Mock::duty[0][0] == 2 && Mock::dutyFrac[0][0] == 0);
		assert(dither.setDutyChanExt(0, (300u << 4) | 8u));
		assert(Mock::duty[0][0] == 301 && Mock::dutyFrac[0][0] == 0);
		assert(dither.setDutyChanExt(0, (300u << 4) | 7u));
		assert(Mock::duty[0][0] == 300);
		dither.setDitherEnabled(true);

		// A fixed duty mid-fade also drops the pending landing fraction.
		dither.setDutyChan(0, 0);
		assert(dither.fadeChanExt(0, (50u << 4) | 3u, 10));
		assert(dither.setDutyChan(0, 40));
		assert(dither.pins_[0].targetFrac == 0 && dither.pins_[0].dutyFrac == 0);
		assert(Mock::duty[0][0] == 40 && Mock::dutyFrac[0][0] == 0);
		drain();
	}
	drain();
	// Spread spectrum sweeps the base frequency in bounded, glitch-safe steps.
	{
		Pwm::Config ssConfig = config; // 8000 Hz, 12-bit
		ssConfig.spreadSpectrum.mode = Pwm::SpreadSpectrumMode::ON;
		ssConfig.spreadSpectrum.WidthPercent = 15;
		ssConfig.spreadSpectrum.Subsampling = 1;
		Pwm ss(pins, ssConfig);
		assert(ss.isInitialized());
		// A one-cycle subsampling interval is clamped to two PWM periods so a
		// pending divider latch completes before the next one is armed.
		assert(ss.spectrumIntervalUs_ == 2 * 1000000 / 8000);
		const int32_t base = 8000;
		const int32_t width = base * 15 / 100;
		const int32_t maxStep = 3 * (width / 16) / 2; // bounded per-step delta
		Mock::freqHistory.clear();
		for(int i = 0; i < 200; ++i) {
			Mock::now += ss.spectrumIntervalUs_;
			poll();
		}
		assert(Mock::freqHistory.size() >= 190);
		int32_t prev = base, minF = base, maxF = base;
		for(const auto& entry : Mock::freqHistory) {
			assert(entry.first == 0);
			const int32_t f = int32_t(entry.second);
			// Never leaves the configured band...
			assert(f >= base - width && f <= base + width);
			// ...and never jumps: each divider re-latch stays small.
			assert(std::abs(f - prev) <= maxStep);
			prev = f;
			minF = std::min(minF, f);
			maxF = std::max(maxF, f);
		}
		// The triangular sweep actually traverses the whole band.
		assert(minF == base - width && maxF == base + width);
		// Steps are deferred while a hardware fade is active.
		assert(ss.fadeChan(0, 100, 10));
		Mock::freqHistory.clear();
		Mock::now += ss.spectrumIntervalUs_;
		poll();
		assert(Mock::freqHistory.empty());
		Mock::complete(0, 0);
		poll();
		Mock::now += ss.spectrumIntervalUs_;
		poll();
		assert(Mock::freqHistory.size() == 1);
		drain();
	}
	drain();
	// A normally initialized instance must release hardware without setFrequency().
	{
		const auto stops = Mock::stops;
		const auto deconfigures = Mock::deconfigures;
		{
			Pwm temporary(pins, config);
			assert(temporary.isInitialized());
		}
		assert(Mock::stops == stops + 1);
		assert(Mock::deconfigures == deconfigures + 1);
		assert(Mock::irq[0][0] == nullptr);
	}
	// Destruction before an already-posted trampoline is also safe.
	{
		auto* discarded = new Pwm(pins, config);
		discarded->setOnFadeDoneCallback([](uint8_t) { assert(false); });
		assert(discarded->fadeChan(0, 0, 0));
		poll();
		assert(discarded->hasPendingCallbacks());
		delete discarded;
		drain();
	}
	// No deferred entry contains an object address, including self-deletion.
	auto* pwm = new Pwm(pins, config);
	pwm->setOnFadeDoneCallback([&](uint8_t) { unlocked(); delete pwm; pwm = nullptr; });
	assert(pwm->fadeChan(0, 100, 10));
	Mock::complete(0, 0);
	drain();
	assert(pwm == nullptr);
	pwm = new Pwm(pins, config);
	assert(pwm->fadeChan(0, 200, 10));
	Mock::complete(0, 0);
	poll();
	auto oldIrq = Mock::irq[0][0];
	auto oldArg = Mock::arg[0][0];
	delete pwm;
	ledc_cb_param_t late{0, 0, 200};
	oldIrq(&late, oldArg); // ISR already running at destruction.
	drain();
	assert(FadeWorker::instanceCount() == 0 && FadeWorker::notificationCount() == 0);
	std::cout << "production worker/state-machine tests passed\n";
}
