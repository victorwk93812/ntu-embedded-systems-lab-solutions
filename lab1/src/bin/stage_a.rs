#![no_std]
#![no_main]

//! Lab 1, Stage A — idiomatic embassy.
//!
//! Task_1: button press -> LED2 blinks 5 s at 1 Hz.
//! Task_2: every 10 s   -> LED2 blinks 2 s at 10 Hz.
//! The LED is behind an async Mutex, so one blink procedure excludes the other.
//!
//! FreeRTOS vocabulary -> embassy:
//!   task              -> #[embassy_executor::task]
//!   binary semaphore  -> Signal<_, ()>
//!   mutex             -> embassy_sync::mutex::Mutex (lock is `async`, guard may live across .await)
//!   EXTI ISR          -> embassy's handler, bound below; we await the edge as a future
//!   timer ISR         -> embassy_time::Ticker (Stage B replaces this with TIM2 + a real ISR)

use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::{bind_interrupts, interrupt};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

// B1 is on PC13 -> EXTI line 13 -> vector EXTI15_10 (shared by lines 10..15).
bind_interrupts!(struct Irqs {
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
});

/// The one LED, owned by a mutex that lives for the whole program.
/// `ThreadModeRawMutex` is enough: only tasks (never an ISR) lock it.
type LedMutex = Mutex<ThreadModeRawMutex, Output<'static>>;
static LED: StaticCell<LedMutex> = StaticCell::new();

/// "Binary semaphores": set from the producer side, awaited by exactly one task.
/// Repeated signals before the task wakes coalesce into one, like a binary
/// semaphore's count saturating at 1.
static BUTTON_SEM: Signal<ThreadModeRawMutex, ()> = Signal::new();
static TIMER_SEM: Signal<ThreadModeRawMutex, ()> = Signal::new();

/// Blink `led` for `total` at `hz`. Holds the LED lock for the whole
/// procedure, across every `.await`, which is exactly what excludes the other task.
async fn blink(led: &LedMutex, who: &str, total: Duration, hz: u64) {
    let mut led = led.lock().await; // parks here while the other task blinks
    info!("{}: acquired LED, blinking {} ms at {} Hz", who, total.as_millis(), hz);

    let deadline = Instant::now() + total;
    let mut half_period = Ticker::every(Duration::from_hz(2 * hz)); // toggle twice per cycle
    while Instant::now() < deadline {
        led.toggle();
        half_period.next().await;
    }
    led.set_low();
    info!("{}: released LED", who);
} // guard dropped here -> the other task's `lock().await` resumes

#[embassy_executor::task]
async fn task_1(led: &'static LedMutex) {
    loop {
        BUTTON_SEM.wait().await;
        info!("task_1: took button semaphore");
        blink(led, "task_1", Duration::from_secs(5), 1).await;
    }
}

#[embassy_executor::task]
async fn task_2(led: &'static LedMutex) {
    loop {
        TIMER_SEM.wait().await;
        info!("task_2: took timer semaphore");
        blink(led, "task_2", Duration::from_secs(2), 10).await;
    }
}

/// Stage A stand-in for the lab's "timer interrupt handler". `Ticker` is driven
/// by the embassy time driver, which is itself a hardware timer (TIM15 on this
/// chip) plus an ISR; we simply do not write that ISR ourselves here.
#[embassy_executor::task]
async fn periodic_10s() {
    let mut every_10s = Ticker::every(Duration::from_secs(10));
    loop {
        every_10s.next().await;
        info!("timer: 10 s elapsed -> signal");
        TIMER_SEM.signal(());
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());

    // LED2 on PB14, moved into static storage exactly once. `init` returns a
    // `&'static` we can hand to tasks; a second call would panic.
    let led: &'static LedMutex = LED.init(Mutex::new(Output::new(p.PB14, Level::Low, Speed::Low)));

    // Button B1 on PC13, active low. `ExtiInput` = GPIO input + EXTI line 13 +
    // the interrupt binding above.
    let mut button = ExtiInput::new(p.PC13, p.EXTI13, Pull::Up, Irqs);

    spawner.spawn(task_1(led).expect("task_1 is spawned exactly once"));
    spawner.spawn(task_2(led).expect("task_2 is spawned exactly once"));
    spawner.spawn(periodic_10s().expect("periodic_10s is spawned exactly once"));
    info!("stage A running: press B1");

    // The lab's "EXTI interrupt handler" from the task's point of view: the
    // real ISR (embassy's) clears the pending bit and wakes this future; this
    // loop then does the semaphore give. Nothing else happens in ISR context.
    loop {
        button.wait_for_falling_edge().await;
        info!("button: falling edge -> signal");
        BUTTON_SEM.signal(());
    }
}
